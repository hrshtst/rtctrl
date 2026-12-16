# Near-1 kHz control: the study's record

*This is the archival record of the near-1 kHz study (2026-11-27 to
2026-12-10), kept as it was written, sitting by sitting. Statements near
the top were true at their date and are superseded further down; the
closing summary is the last section. For the loop as it stands, its
prerequisites and the settings to run, read
[near-1 kHz control](../hardware/near-1khz.md); for the control law,
[the joint PD](../theory/joint-pd.md).*

This page describes the reply-paced 1 kHz loop: why it exists, how it is
paced, the limits agreed for it, and what has been measured so far. It
replaces the strict qualification route of
[control-rate qualification](../hardware/control-rate.md) for the 1 kHz goal; that page
remains the record of the earlier investigation. The 100 Hz loops and their
limits are unchanged.

**Status (2026-11-30).** The pacing is measured on the arm with torque off
and with torque on, and meets every limit below at 4 Mbps in both. The loop
exists in the library, is wired into `x7_float --loop reply`, and passes its
simulation and emulator tests. After the external review of the release
procedure, the gravity float ran on the arm on this loop on 2026-11-30
(five logged runs, about 193 s with torque on). The first feedback
controller, a PD on the wrist alone (`x7_pd`, last section), ran on the arm
on this loop the same day at all three of its gain levels, first with its
original velocity estimate and then with an optional one that keeps encoder
noise out of the torque. The external reviewer sees its design and results
before any other joint is put under feedback.

## The constraint: the adapter's 1 ms tick

The USB serial adapter (FT232H, latency timer 1 ms) hands received bytes to
the host only on its own 1 ms tick. A reply that is complete just after a
tick waits a full extra millisecond. A loop on a host timer drifts against
that tick: on 2026-11-28 the 1000 Hz host-timer probe averaged 658 Hz.
Latency timer 0 withholds data on this adapter and is not an option.

## The design: a reply-paced loop

One thread does everything, with no host timer:

1. wait for the feedback reply (Fast Sync Read, motion-only window);
2. compute the command from that feedback and its measured timestamp;
3. send the goal-current write and the next read request back to back;
4. go to 1.

The adapter's tick becomes the clock, so the loop cannot drift into the bad
phase. A missed tick costs one 2 ms cycle and the loop recovers by itself.
The controller never assumes a fixed period: it uses the measured time of
each feedback sample.

In the library this is `arm::ReplyPacedArm`, an `arm::Arm` whose calling
thread performs the bus I/O through `hw::CraneX7`'s inline cycle calls. It
reuses, unchanged, the current limiter (effort and current clamp plus the
soft position-limit gates), the host deadman, the servo Bus Watchdog and the
verified release. `arm::run` drives it with the sample policy for this
regime (next section).

The thread should run under a real-time policy on a dedicated CPU, because
the bounded read polls the port while it waits.

## Limits for the 1 kHz regime

Agreed with the owner on 2026-11-27 as new limits for a new regime, not as a
change to the 100 Hz ones.

| Quantity | Limit |
|---|---|
| Mean rate over any 10 s window, after the first second | at least 990 Hz |
| Feedback interval, p99 | at most 1.1 ms |
| Feedback interval, p99.9 | at most 2.1 ms |
| Feedback interval, maximum in a 60 s run | at most 5 ms |
| Read and write failures in a 60 s torque-off run | zero |

The loop's own behaviour:

| Event | Behaviour |
|---|---|
| Feedback interval up to 10 ms | carry on with the measured time; intervals above 5 ms are counted and reported |
| Feedback more than 10 ms after the previous sample (after activation, for the first sample) | the sample is refused, no command follows, the run stops and the arm is released |
| A read that could not leave within those 10 ms | not sent; the run stops and the arm is released |
| Three failed reads in a row | the run stops and the arm is released |
| A command computed from feedback older than 10 ms | refused; the run stops and the arm is released |
| A failed write | the run stops and the arm is released |

"Released" is the verified shutdown every powered app uses: zero goal
current, torque off, and bus silence (so the servo watchdogs act) if that
does not complete. As with any stop of a current-mode session, the arm then
falls limp.

The arm enforces the 10 ms deadline itself, from its activation on, so it
does not depend on the runner (whose policy is a second layer and exempts
its first pair of samples for the 100 Hz arm). The arm also records why it
stopped, and the app prints and logs that reason.

A failed read is retried without a write in between, so the servos keep
their last goal current meanwhile. In `x7_float --loop reply` a reply later
than 3 ms counts as a failed read and the bus then stays quiet for 2 ms
(one adapter tick plus a full reply) before the retry. One lost or corrupted
reply therefore costs an interval of about 6 ms and the run carries on.
After a second failure in a row, about 8.5 ms after the last good sample,
the quiet period would hold a third read past the deadline, so the arm stops
there without sending it; the release writes leave when the quiet period
ends, about 10.5 ms after the last good sample (measured on the emulator).
The host deadman (250 ms) and the servo Bus Watchdog (100 ms) stay armed and
unchanged behind these rules; during a complete stall of the host process
only the servo watchdog acts.

The goal-current write is a broadcast with no acknowledgement: a servo can
miss one while the next read succeeds. The "applied" values in a log are
therefore the host's record of what it sent; the measured current and the
posture are the evidence of what the servos did.

`tools/rate_limits.py` computes the first table from a probe log or from a
reply-paced `x7_float` log, and prints PASS or FAIL per limit. For a float
log it also judges how the run ended: a run stopped by the loop fails
whatever its timing shows, the final sample that has no log row is included,
and a run too short to hold a full 10 s window is labelled a short run.

## Measurements (2026-11-28, torque off)

`x7_bus_timing` with the production traffic of current mode (Fast Sync Read,
motion-only feedback with a full read every 100 cycles, goal-current write),
SCHED_FIFO 80 on CPU 3, 60 s per run. The servos were switched from 3 Mbps to
4 Mbps with `dxl_set_baud` between the second and third run.

| Run | Mean rate | p99 | p99.9 | Max | Failures | Verdict |
|---|---|---|---|---|---|---|
| Host timer, 3 Mbps | 658.1 Hz | 2.019 ms | 2.036 ms | 2.104 ms | 0 | FAIL |
| Reply-paced, 3 Mbps | 999.994 Hz | 1.018 ms | 1.034 ms | 1.993 ms | 0 | PASS |
| Reply-paced, 4 Mbps | 1000.025 Hz | 1.018 ms | 1.031 ms | 1.126 ms | 0 | PASS |

At 3 Mbps the only two long intervals fell on full-feedback cycles: the
longer reply only just fits before the tick. At 4 Mbps none occurred.

A pause inserted in every cycle, standing in for controller computation,
gives the time budget between the reply and the next request at 4 Mbps
(15 s per run):

| Pause | Mean rate | Max interval | Verdict |
|---|---|---|---|
| 100 us | 1000.016 Hz | 1.137 ms | PASS |
| 200 us | 1000.006 Hz | 1.162 ms | PASS |
| 300 us | 999.948 Hz | 1.898 ms | PASS (one long interval) |
| 400 us | 944.5 Hz | 2.059 ms | FAIL |

The loop is therefore designed for at most about 200 us of host work per
cycle. The logs are in the data archive under `near1k-20261128/`
([manifest](data-archive.md)).

## Measurements (2026-11-30, torque on)

`x7_float --loop reply` on the arm with the vendor calibration, SCHED_FIFO 80
on CPU 3, 4 Mbps: gravity compensation only, the operator supporting,
releasing and ending each run by the procedure below. The same sitting
began with a 60 s torque-off probe at the float's read deadline (budget
3 ms, guard 2 ms) and a 100 Hz float as the reference.

| Run | Length | Lowest 10 s window | p99 | p99.9 | Max | Failures | Ended by |
|---|---|---|---|---|---|---|---|
| Probe, torque off | 60.0 s | 999.9 Hz | 1.019 ms | 1.034 ms | 2.182 ms | 0 | deadline |
| Float 1 | 14.2 s | 1000.0 Hz | 1.019 ms | 1.039 ms | 1.155 ms | 0 | operator |
| Float 2 | 23.5 s | 1000.0 Hz | 1.019 ms | 1.038 ms | 1.164 ms | 0 | operator |
| Float 3 | 53.3 s | 1000.0 Hz | 1.018 ms | 1.032 ms | 1.234 ms | 0 | 50 s window |
| Float 4 | 52.6 s | 1000.0 Hz | 1.020 ms | 1.031 ms | 1.111 ms | 0 | 50 s window |
| Float 5 | 49.7 s | 1000.0 Hz | 1.018 ms | 1.030 ms | 1.101 ms | 0 | operator |

Every run's verdict from `rate_limits.py --check` is PASS, every float log
validates with `check_float_log.py --reply`, and every run ended with the
verified shutdown. With torque on, no feedback interval exceeded 1.5 ms. One
earlier supported run of 8 s without a release marker (the planned first
contact) reported the same on its console summary; its log was not kept.

What the arm did:

- **Float 1:** at rest for the 9.5 s between the marker and the end; the
  base yaw crept 0.6 degrees and every other joint stayed within 0.2
  degrees. Whether the operator's hands were off was not recorded.
- **Floats 2 to 5:** the operator moved the arm by hand between postures
  for most of each run, at joint speeds up to 175 deg/s. In the stretches
  at rest (2.5 to 7 s each) no joint changed by more than 0.3 degrees.
- **Current:** on every joint the measured current followed the applied
  command within 0.013 Nm on average and within 0.29 Nm at worst (during
  fast motion). The limiter never clamped or gated a command.

What this does not show:

- The gap limits are stated per 60 s run. The app bounds a run at 60 s and
  its window at 50 s, so the longest powered run is 53 s; the 60 s figure
  is covered with torque off only.
- No hands-off hold longer than about 7 s was recorded at 1 kHz, so the
  posture drift is not compared with the 100 Hz float.
- None of these runs is acceptance evidence for the float: that acceptance
  was defined at 100 Hz, and a run the operator ends is never evidence.

The logs are in the data archive under `near1k-s2-20261130/`
([manifest](data-archive.md)).

## Simulation and emulator checks

- **Simulation** (`gravity_1khz_sim_test`): gravity compensation on the
  simulated arm at a 1 ms period, behind a one-cycle command lag (about
  1.5 ms effective dead time) and with random 2 to 4 ms gaps about once per
  100 cycles, drifts 9.2 mrad in 10 s; the 100 Hz acceptance bound is
  50 mrad. The gaps contribute under a microradian. A 7 ms gap is counted
  as a long interval, and a 12 ms gap stops the run.
- **Emulator** (`x7_float_reply_smoke`, `reply_paced_pty_tests`): the whole
  app runs on the pty emulator in reply mode, including the position-mode
  start, the preloaded switch to current mode, the release marker and the
  marker timeout. A scripted lost reply costs one read failure and the run
  continues; two in a row stop the reads at about 8.5 ms with no third read.
  A second ENTER ends the run, and one within 1 s of the previous ENTER is
  ignored.
  With the console's reader stalled (a pipe, and a terminal that resumes
  reading only after the app has exited), the loop keeps its timing, the run
  ends normally, and nothing the reader sees afterwards tells it to let go.
  These tests presume a quiet host. The emulator answers on its own polling
  tick of about 1.05 ms, so it shows about 950 Hz and cannot meet the rate
  limit; that is a property of the emulator.
- **Host work per cycle** on the emulator: about 2 us from the reply to the
  write (gravity torque and limiter) and at most about 0.1 ms from the write
  to the next read request (the log row), inside the 200 us budget.

## Running the float on this loop

```sh
./build/apps/x7_float --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --log <unique name>.csv \
  --evaluation-time 5 15
```

Every gate of the 100 Hz float stays as it is: the approved vendor
calibration, the exclusive log, the position-mode start with the soft-limit
check, the gravity preload, the release marker and the verified shutdown
(see [usage](../guide/usage.md)).

The release procedure is the same on both loops (owner decision
2026-11-29), and the program never tells the operator when to let go. Text
on a terminal can be shown late (the system only reports that a line was
accepted, not that it was drawn), so a "release now" line could appear
after the run had ended and the arm was limp. Both transitions therefore
happen at the operator's command:

1. A `READY` line says the float has started and to keep supporting the
   arm. Keys typed before it are discarded: `READY` is printed, and a key
   accepted, only once standard input has been found empty.
2. The operator presses ENTER as they let go. ENTER only marks the time.
3. The arm floats for as long as the operator wants. To end, they take hold
   of the arm again and then press ENTER a second time: the run ends and
   the arm goes limp in their hands. An ENTER within 1 s of the previous
   one is ignored, so a double press or a held key's repeats do not end the
   run at the moment of release; an ENTER that arrives after a gap of 1 s
   or more does.
4. The timers are backstops. Without a second ENTER the run ends the
   evaluation time after the first; without any ENTER it ends 8 s after the
   start. Either way the arm then goes limp, so a hand stays under it.

What differs in reply mode:

- the control thread takes the real-time policy before any bus contact, and
  a refused policy stops the app there;
- the operator instructions are printed before the switch to current mode,
  because nothing retransmits the preload afterwards and the first cycle
  must follow the switch at once;
- the once-per-second console report is dropped, and a loop summary (rate,
  intervals, failures, reply-to-write times, and why the arm stopped the
  loop, if it did) is printed after the run;
- the control thread never waits for the console. Its few lines (`READY`,
  the marker acknowledgement, an ignored press, event marks) are written
  without blocking; a
  line the console refuses is dropped and counted, and the run carries on.
  A regular file as standard output is refused, because a write to it can
  wait on its storage; pipe the output instead;
- the log carries `# loop: reply`, the loop's parameters, and a footer with
  its counters. `check_float_log.py --reply` validates it; every other mode
  of the checker refuses it, since the float acceptance was defined at
  100 Hz.

Gravity compensation is the first powered test because its command depends
only on the measured posture: no feedback gain depends on the loop rate, so
the run exercises the loop itself (timing, limiter, writes, stop rules)
with a control law already accepted on the arm.

## The wrist PD: the first feedback controller on this loop

`x7_pd` is the float with one addition: the wrist rotation joint (canonical
joint 6, servo id 8) runs a PD with gravity feedforward (`arm::JointPd`),
and every other joint floats as before. It is the same program as
`x7_float` (one implementation, two binaries), so the start, the release
procedure, the backstops, the verified shutdown and the log are the
float's.

```sh
./build/apps/x7_pd --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --level 1 [--move] \
  --log <unique name>.csv
```

`--loop` has no default here: every PD run names its loop. On the 100 Hz
loop (`--loop grid`) only level 1 runs and `--velocity-hysteresis` is
refused, because the higher levels and the hysteresis are qualified in
simulation on the reply-paced loop alone (level 3 oscillates against the
cap at 100 Hz in simulation).

**Status (2026-11-30).** It ran on the arm at all three gain levels on this
loop and at level 1 on the 100 Hz loop (results in "On the arm" below). The
velocity estimate turns encoder noise into torque ripple at 1 kHz. A
variant that keeps most of it out exists as an option
(`--velocity-hysteresis`, "The velocity estimate and the ripple" below). It
ran on the wrist the same day at all three levels and cut the ripple to
about a fifth; it costs stability margin in simulation, so it is not the
default.

The control law on the wrist:

    tau = g(q) + clamp(Kp (q_ref - q) + Kd (dq_ref - v), +-0.5 Nm)

- **Velocity** `v` comes from the encoder position on the host: a backward
  difference over the measured interval, low-passed at 3 ms. The servo's
  own velocity reading is not used. In the 1 kHz logs of 2026-11-30 it
  lagged the encoder by 49 to 52 ms on every joint, as it does at 100 Hz,
  and a damping term on a signal that late drives instead of damps.
- **Reference:** the position at the operator's release marker. Until the
  first ENTER the PD is off and the wrist floats like every other joint;
  the sample after the ENTER fixes the reference (the anchor) and starts
  a 0.5 s gain ramp, so engaging never steps the torque. In the sittings
  of 2026-11-30 the reference was still taken at the first cycle; the
  external review found that a joint repositioned during the supported
  phase is then let go against a stale posture (the elbow had moved 22 to
  36 degrees by the marker), and the app was changed before any run on
  another joint. With `--move`, one minimum-jerk motion of 0.3 rad out
  and back at no more than 0.5 rad/s (the bring-up rule's first motion)
  starts 2 s after the marker. Its direction is chosen at the marker from
  the anchor's room to the soft limits, so the whole excursion is checked
  against the limits with the posture the reference really uses; with too
  little room either way the motion is refused and the wrist just holds.
  An anchor outside the soft limits refuses it too, whatever the room on
  the other side (the joint can be carried there after the startup posture
  check, and the motion's return leg would end outside the limit).
- **The cap** of 0.5 Nm on the feedback torque is the only new limit
  (owner decision 2026-11-30). Nothing stops a run on tracking error or
  speed: the operator cuts the power on any undesirable motion. The log
  records the reference, the velocity estimate, the feedback torque and
  whether the cap acted, on every row.
- **No integral term.** Friction leaves a steady error of its torque
  divided by `Kp`, and the log shows it. An integrator hunted against
  stiction on this arm at 100 Hz.
- **Gains are in requested torque.** The vendor calibration scales every
  commanded torque (0.81 on this joint), the feedback term included.

The gain levels (`--level`; all three ran on the arm on 2026-11-30):

| Level | Kp [Nm/rad] | Kd [Nm s/rad] | Origin |
|---|---|---|---|
| 1 | 1.2 | 0.10 | the stiffness the 100 Hz controller used on this joint |
| 2 | 2.5 | 0.15 | |
| 3 | 5.0 | 0.25 | the motion-controller settings of Oaki et al. (2026), 1000 s^-2 and 50 s^-1, times 0.005 kg m^2 |

### Simulation (`joint_pd_1khz_sim_test`)

The simulated arm at a 1 ms period, behind one cycle of command dead time,
encoder quantization and frequent missed ticks, the other joints floating.
The simulated arm's inertia is a setting, not a measurement: the
simulation adds one "reflected inertia" value to every joint, 0.05 kg m^2
by this project's engineering estimate. Every check also runs with a tenth
of it, which is the order of the per-axis constants reported by Oaki et al.
Those constants are settings of their motion controller in their units;
they do not bound the physical inertia of any joint of this arm. The two
values bracket the simulation's sensitivity, nothing more.

| Check | Inertia 0.005 | Inertia 0.05 |
|---|---|---|
| Hold against 0.2 Nm, levels 1 to 3 | deflects by the load over `Kp`, returns within one encoder step | stable, lightly damped (the sim has only a small viscous damping): rings for one to two seconds |
| 0.3 rad motion, largest tracking error at levels 1 / 2 / 3 | 11 / 6 / 3 mrad | 84 / 44 / 19 mrad |
| Largest feedback torque in the motion, levels 1 / 2 / 3 | 0.04 / 0.06 / 0.11 Nm | 0.14 / 0.16 / 0.16 Nm |
| Twice the top gain with 5 ms of extra dead time (default velocity estimate) | stable | stable |
| A push above the cap | the feedback saturates at 0.5 Nm, the wrist gives way and returns | same |

At 100 Hz with two cycles of dead time, level 1 holds with both inertias,
and level 3 oscillates against the cap with the light one. That is the
difference the 1 kHz loop is expected to show on the arm; the comparison
run on the 100 Hz loop therefore uses level 1 only.

The simulation has no backlash, gear flexibility or Coulomb friction. It
is not free of dissipation: every joint carries a small viscous damping
term scaled to its inertia. A pass is necessary, never sufficient.

### On the arm (2026-11-30)

One sitting, wrist only, the operator at the arm: a 60 s torque-off probe,
then hold runs (the operator twists the gripper and lets go) and move runs
(the 0.3 rad motion) at levels 1, 2 and 3 on the reply-paced loop, then
level 1 on the 100 Hz loop. Every log validates with
`check_float_log.py --pd`, every run ended with the verified shutdown, and
the operator saw and heard nothing unusual in any run.

**Timing.** The twelve powered runs on the reply-paced loop (about 161 s
with torque on) meet every limit above: no read or write failure, and one
feedback interval above 1.5 ms (1.63 ms). The probe's lowest 10 s window is
1000.0 Hz and its largest gap 1.17 ms.

**The 0.3 rad motion** (17.2 degrees out and back, reference speed at most
0.5 rad/s):

| Loop | Level | Largest error in the motion | Error at rest afterwards | Largest feedback torque |
|---|---|---|---|---|
| 1 kHz | 1 | 2.0 deg | 0.8 deg | 0.08 Nm |
| 1 kHz | 2 | 1.25 deg | 0.44 deg | 0.12 Nm |
| 1 kHz | 3 | 0.77 deg | 0.18 deg | 0.16 Nm |
| 100 Hz | 1 | 2.0 deg | 0.6 deg | 0.06 Nm |

**Twists by hand:**

| Loop | Level | Deflections | Largest feedback torque | Rest position after release |
|---|---|---|---|---|
| 1 kHz | 1 | six, 7 to 18 deg | 0.44 Nm | 1 to 1.9 deg short |
| 1 kHz | 2 | five, 3.7 to 5.3 deg | 0.29 Nm | 0.35 to 0.5 deg short |
| 1 kHz | 3 | four, 2.6 to 2.8 deg | 0.34 Nm | 0.1 to 0.3 deg short |
| 100 Hz | 1 | five, 4.8 to 9.3 deg | 0.22 Nm | 0.5 deg short |

- **The cap never acted.** The feedback torque matched `Kp` times the
  deflection plus the damping term on every row.
- **Every return was overdamped:** about 0.3 to 0.4 s, no overshoot, no
  ringing, at every level and on both loops. The joint has far more
  friction than the simulation, which has only a small viscous term.
- **The rest error is friction.** It corresponds to 0.02 to 0.04 Nm of
  feedback torque left standing at each level, the expected result without
  an integral term.
- **No other joint was disturbed:** during the motions the floating joints
  stayed within 0.5 degrees, except 3.4 degrees on the forearm twist in the
  level 2 run (not investigated).

**Torque ripple at rest (open).** The wrist encoder flickers between two
neighbouring counts, at 100 to 500 changes per second in most rest
positions and at a few per second in others. It does so in the plain float
runs as well, with a zero command on that joint, so it is sensor noise and
not an oscillation of the controller. At 1 kHz one count in one cycle is an
apparent 1.5 rad/s, or 0.38 rad/s after the 3 ms low-pass, and the damping
term turns each flicker into a torque pulse (ripple figures are per second
of rest, the largest over the sitting):

| Level | Pulse per flicker | Commanded ripple at rest, peak to peak | Measured current ripple, standard deviation |
|---|---|---|---|
| 1 | 0.04 Nm | up to 0.12 Nm | up to 0.011 Nm |
| 2 | 0.06 Nm | up to 0.13 Nm | up to 0.014 Nm |
| 3 | 0.10 Nm | up to 0.19 Nm | up to 0.036 Nm |

On the 100 Hz loop the same flicker gives pulses of 0.014 Nm, because one
count over 10 ms is a tenth of the apparent speed. The ripple did no harm
at these gains, but it grows with `Kd`. The next section is about what
can be done.

What this does not show:

- **No benefit of 1 kHz over 100 Hz yet.** At level 1 the two loops behave
  alike, as the simulation predicted. Levels 2 and 3 were not tried at
  100 Hz, so the comparison is not made where the loops are expected to
  differ.
- **No inertia estimate.** Nothing rang after a release, so the wrist's
  real inertia is still unknown; the two simulated values are settings,
  not bounds.
- **Short runs, one joint.** The longest run is 24 s, the wrist is the
  lightest axis, and whether the operator's hands were off the arm in the
  move runs was not recorded.
- **Five of the fourteen controller logs do not exercise the PD:** three
  hold runs without a twist, one hold run in which the wrist bend joint was
  moved instead, and one move run that ended on the marker timeout. They
  are kept and are valid timing data.

The logs are in the data archive under `near1k-s3-20261130/`
([manifest](data-archive.md)).

### The velocity estimate and the ripple

Worked out after the first wrist sitting, in simulation and by replaying
estimators on the recorded encoder data, then run on the wrist in a second
sitting the same day (end of this section).

**The option.** `x7_pd --velocity-hysteresis` changes the velocity estimate
in two ways (`JointPd::setVelocityHysteresis`,
`setVelocityResidualTau`):

1. **A hysteresis of just over one count** sits in front of the
   difference. The position that is differentiated follows the reading
   only when the reading leaves a band of one count around it, so a
   flicker of one count gives no velocity at all. This path keeps the
   3 ms low-pass, so real motion is seen as fast as before.
2. **What the hysteresis holds back** (never more than one count) is
   differentiated behind its own 30 ms low-pass and added. Without this
   second path the estimate is blind inside the band: the simulated wrist
   then settles its last count late, or with the heavy inertia and no
   Coulomb friction never.

The proportional term always uses the raw reading. The default estimate is
unchanged: it is the one that ran on the arm.

**What it buys.** Torque ripple at rest, standard deviation, levels
1 / 2 / 3:

| Source | Default estimate | With the option |
|---|---|---|
| Replay on the sitting's encoder data (commanded) | 20 / 21 / 52 mNm | 2.4 / 2.6 / 6.2 mNm |
| Simulation, flicker on every second reading | 24 / 41 / 68 mNm | 4.6 / 7.9 / 14 mNm |

Peak to peak at level 3 the replay goes from 185 to 19 mNm. The replay is
open loop: it shows what the estimator would have output on those
readings, not the closed loop.

**What it costs.** Smoothing the velocity is phase lag in the damping. The
simulated margin corner (twice the top gain with 5 ms of extra dead time,
light inertia, no Coulomb friction) shows it:

| Velocity estimate | Margin corner | Ripple against the default |
|---|---|---|
| Default (3 ms low-pass) | settles | 1 |
| 5 ms low-pass | settles | about 0.7 |
| 10 ms low-pass | oscillates, about 3 mrad | about 0.4 |
| 20 ms low-pass | unstable, saturates at the cap | about 0.25 |
| Hysteresis alone | oscillates, about 7 mrad | about 0.08 |
| The option (hysteresis and the 30 ms path) | oscillates, about 7 mrad, torque 0.1 Nm standard deviation | about 0.2 |

At the nominal dead time the option settles cleanly at every level, and at
twice the top gain as well; it passes the same hold and motion checks as
the default with both inertias. Only the stressed corner is lost. No
estimator tried cuts the ripple by more than a third and keeps that corner.

That is why the option is not the default. Whether the corner matters on
the arm is open: the real joint has Coulomb friction that the simulation
lacks (it was overdamped at every level), and friction is what stops a
small oscillation.

**On the arm (2026-11-30, second wrist sitting).** A 60 s torque-off probe,
then a hold run (twists by hand) and a move run with the option at each of
levels 1, 2 and 3, and two level 3 rest runs with the default estimate. The
eight powered runs (about 148 s with torque on) meet every timing limit: no
failure, largest gap 1.22 ms. Every log validates with
`check_float_log.py --pd`, the cap never acted, and the operator saw and
heard nothing unusual.

Feedback torque at rest, standard deviation, in the seconds in which the
encoder flickered (50 to 460 changes per second):

| Level | With the option (measured) | Default estimate replayed on the same readings |
|---|---|---|
| 1 | up to 3 mNm | 9 to 15 mNm |
| 2 | up to 5 mNm | 15 to 16 mNm |
| 3 | up to 7 mNm | 22 to 33 mNm |

Peak to peak it stayed within 23 mNm at level 3 (190 mNm in the first
sitting), and the measured current ripple there was about 4 mNm (up to
36 mNm in the first sitting). About half of what is left is the
proportional term acting on the one count. The two rest runs with the default estimate are
not a like-for-like reference: the joint happened to rest where the encoder
hardly flickered (under 40 changes per second), so the comparison column is
a replay, as before.

Tracking and returns with the option:

| Level | Largest error in the motion | Error at rest afterwards | Twists | Return |
|---|---|---|---|---|
| 1 | 1.9 deg | 0.5 deg | six, 5.5 to 6.9 deg | 0.3 to 0.4 s, no overshoot |
| 2 | 1.2 deg | 0.1 deg | six, 2.7 to 3.3 deg | 0.3 to 0.4 s, no overshoot |
| 3 | 0.8 deg | 0.1 deg | six, 2.3 to 3.1 deg | 0.3 to 0.4 s, no overshoot |

The motion is tracked as with the default estimate, the error left at rest
is the same or smaller, and after the last twist at level 3 the joint
stayed within one count for 7 s. These runs are at the nominal gains and
dead time: they do not test the margin corner. One start was refused
because the shoulder tilt was outside its start range; the app writes
nothing in that case, and the empty log is kept.

The logs are in the data archive under `near1k-s4-20261130/`
([manifest](data-archive.md)).

### Log

A wrist-PD log says `# run_mode: wrist-pd`, records the gains, the
velocity estimate (`vel_hyst_rad` and `vel_res_tau_s`, both 0 for the
default), the motion and `anchor=release` on a `# pd:` line, appends
`pd_q_ref`, `pd_dq_ref`, `pd_v`, `pd_tau` and `pd_clamped` to every row,
and ends with a `# pd_summary:` line: whether and when the PD engaged, the
motion's start and signed amplitude or its refusal, and three counts kept
apart: updates in which the PD cap acted, and rows in which the downstream
limiter clamped the wrist's command or gated it at a soft position limit.
Logs of 2026-11-30 predate `anchor=release` (and the first sitting's the
estimator keys); they anchor at the first row.
`check_float_log.py --pd` validates it, recomputing the feedback torque
and the reference from the row's own values; every other mode of the
checker refuses it, so it can never pass as float evidence.
`rate_limits.py` reads the reply-paced ones as it reads the float's.

## The motion stop and the elbow PD (after the gate-2 review)

**Status (2026-11-30).** Software, simulation and emulator only: none of
this has run on the arm. The elbow is the next joint; all seven arm joints
holding at once come after it.

### The motion stop

A healthy bus and a capped feedback torque do not bound the motion: the
gravity term is not capped, and a disturbance can exhaust the PD's 0.5 Nm
while every packet arrives on time. `x7_pd` therefore ends a run by itself
when, after the release marker, any of the seven arm joints (held or
floating, the gripper excepted)

- is more than **30 degrees** from where it was at the sample that engaged
  the PD (the release posture), or
- has moved faster than **2 rad/s**, taken as a displacement over at least
  50 ms, never as a one-sample difference (one encoder count reads
  1.5 rad/s in a 1 ms difference and 0.03 rad/s over 50 ms).

The stop is the run's ordinary verified shutdown: the PD and the gravity
support end and the arm goes limp, so the operator stays positioned to take
it. After the shutdown the console prints a closing `MOTION STOP` block
with the joint and the value, the run counts as unsuccessful, and the log
keeps the row that tripped.

The stop does not wait for the console. The reply-paced loop also writes
one `MOTION STOP` line in the cycle that trips, through its non-blocking
console (a line the console refuses is dropped and counted). The 100 Hz
loop writes nothing in that cycle: its lines are ordinary buffered output,
and a write to a console nobody reads (a full pipe behind a stalled reader)
would hold back the stop and the shutdown with it. An emulator case stalls
the reader, fills the pipe and checks, on both loops, that the log's closing
summary (written after the verified shutdown) appears while the console is
still unread. The 100 Hz loop's other lines (`READY`, the marker's
acknowledgement, the motion's start, the once-a-second torque comparison)
are still ordinary output: if one of them blocks, the run ends by the host
deadman (250 ms without a command) and the servos' bus watchdog, not by
the verified shutdown.

The limits are wide on purpose (owner's decision): they are a backstop
behind the operator's power cutoff, far outside the planned motions (the
reference moves 0.2 to 0.3 rad at up to 0.5 rad/s), and there is no stop on
tracking error and none on PD saturation, since a nudge by hand saturates
the PD by design. Before the release marker nothing is checked: the
operator is positioning the arm.

In the two wrist sittings the planned motions stayed far inside (at most
18 degrees and 1.6 rad/s over 50 ms, both from twisting the wrist by hand
and letting it spring back). Two runs of the second sitting would have been
stopped all the same: the floating forearm twist (joint 4) turned by 78 and
95 degrees within two to four seconds of the marker, at up to 1.3 rad/s,
while every other joint stayed still to the count. It was already creeping
before the marker in both, and came to rest where it rested in most other
runs. The log cannot tell a hand from gravity, but the picture is that of
the float's gravity compensation tipping the forearm over from a balance
point near zero twist with the wrist bent by about 50 degrees. Whatever
moved it, a floating joint turning that far after release is what the stop
is for.

The logic is `apps/gravity/motion_envelope.hpp` (unit tested); the log
records the limits on a `# motion_stop:` line and the outcome, with the
largest displacement and speed of each joint, on a `# motion_stop_summary:`
line, and `check_float_log.py --pd` recomputes the stop from the rows.

### The elbow PD

`x7_pd --joint elbow` puts the same controller on the elbow (canonical
joint 3, servo id 5) with its own tuning (`tuning::elbow_pd`); `--joint
wrist` is the default and unchanged. The elbow runs on the reply-paced loop
only, with the default velocity estimate only. Its reference motion is 0.2
rad out and back at up to 0.3 rad/s.

The 100 Hz loop's elbow gains (4.2 Nm/rad, 0.7 Nm s/rad) are not carried
over, for two reasons that both point at the damping gain:

- **Ripple.** At 1 kHz one encoder count passes the default velocity
  estimate as a pulse of 0.38 rad/s, so `Kd = 0.7` gives 0.27 Nm per count
  against a 0.5 Nm cap. The budget is what the wrist ran cleanly at its top
  level: 0.10 Nm per count, `Kd <= 0.25`.
- **A flexible transmission.** On the project's two-mass joint (motor-side
  torque, link-side position) a planted mode grows once `Kd` exceeds about
  `2 zeta omega (J_m + J_l)`: the cubic coefficient of the loop's
  characteristic polynomial is the transmission's own damping alone, so
  neither a faster sample rate nor a shorter delay moves the bound. The
  simulation reproduces the review's counterexample (the shoulder analog
  with 6 Nm/rad and 1 Nm s/rad: +0.29 1/s at 4.45 Hz).

`Kp` is then paired with `Kd` so that the rigid joint keeps a damping ratio
of 0.34 to 0.54 without any friction, over a reflected rotor inertia of
0.005 to 0.05 kg m^2 on top of the model's 0.031 kg m^2 of link inertia:

| Level | `Kp` [Nm/rad] | `Kd` [Nm s/rad] | Pulse per count [Nm] | Deflection under 0.15 Nm |
|---|---|---|---|---|
| 1 | 0.6 | 0.15 | 0.057 | 14 degrees |
| 2 | 1.0 | 0.20 | 0.077 | 8.6 degrees |
| 3 | 1.5 | 0.25 | 0.096 | 5.7 degrees |

The price is a soft hold. The steady error from friction and from any
gravity-model error is their torque divided by `Kp`, several times the
wrist's, and it will be measured, not hidden by an integral term.

### Simulation (`joint_pd_elbow_sim_test`)

**Rigid arm.** The simulator's own viscous damping is 1 Nm s/rad on the
elbow at its default setting, four to six times the PD's damping gain, so a
hold that only passes with it says nothing about the PD (one case pins
this: the overshoot of 28 % disappears with it). The acceptance cases run
with the elbow's simulator damping at zero, and vary separately the
elbow's rotor inertia (0.005, 0.02, 0.05 kg m^2) and the other joints'
(0.05, 0.005):

- Hold against 0.15 Nm for 3 s, then release: the deflection is the load
  divided by `Kp` within a tenth, the return overshoots by 4 to 28 % of it
  and rests within two encoder counts after 6 s, at every level.
- The floating joints move while the elbow swings, by inertial coupling:
  the shoulder tilt most, 1.2 to 3.7 degrees while the elbow is 6 to 18
  degrees from its reference, and they return with it. Nothing but inertia
  holds them in the simulation.
- The reference motion: largest error 0.7 to 5.7 degrees (no inertia
  feedforward, so the lag is about `J a / Kp`), back within two counts.
- Twice the top level's gains with 5 ms of extra dead time still settle.
- Encoder flicker (a coin toss on every reading, harsher than the arm's):
  the top level gives 0.19 Nm peak and 0.063 Nm standard deviation, what
  the wrist's top level gives in the same simulation; the 100 Hz gains
  reach the cap on flicker alone.
- The motion stop with good communications: 2 Nm on the held elbow, or
  1 Nm on the floating forearm twist, ends the run 0.11 to 0.13 s later,
  by the speed limit, 8 to 9 degrees from the release posture.

**Flexible joint.** The elbow's inertia with a planted transmission mode,
released from a 0.05 rad gear deflection:

| Planted mode | `Kd` bound [Nm s/rad] | Ladder (0.15, 0.20, 0.25) | 100 Hz gains (0.7) |
|---|---|---|---|
| 13 Hz, damping ratio 0.05 | 0.29 to 0.66 | decays at every level, with 1 and 3 cycles of delay | sustained against the cap: 2 to 3 degrees peak to peak |
| 4.5 Hz, damping ratio 0.03 | 0.06 to 0.14 | **grows at every level** | grows |

Two things in that table are recorded as they are:

- The top level on the lightest rotor assumption is within 15 % of the
  13 Hz bound. The mode decays, but the encoder's counts keep a 13 Hz
  motion of under two counts alive there (0.10 Nm of torque). Levels 1 and
  2 come fully to rest.
- No level decays on a 4.5 Hz mode planted at the elbow's inertia, and the
  0.5 Nm cap does not keep the result small: the simulated link ends up
  swinging by 29 to 41 degrees peak to peak. The motion stop ends it by
  its speed limit within about two seconds, with the link still about
  5 degrees from where it started at the moment of detection (how far a
  real link travels after the torque is off is not measured). Such a mode would mean a transmission of
  3 to 15 Nm/rad between the motor and the encoder, which the elbow's
  1.3 Nm of gravity load would wind up by 5 to 22 degrees; and by the same
  bound (at most 0.085 Nm s/rad at the wrist's inertia) all three wrist
  levels would have been above it, yet the wrist ran cleanly. Neither
  argument is a measurement of the elbow. The first elbow hold at level 1 is that
  measurement, behind the cap, the motion stop and the power cutoff.

The simulation still has no Coulomb friction and no backlash. A pass is
necessary, never sufficient.

### On the arm (2026-12-01)

One sitting on the elbow, reply-paced loop, SCHED_FIFO 80 on CPU 3, one run
at a time with the log of every run checked on all seven arm joints before
the next. A 60 s torque-off probe came first (lowest 10 s window 999.9 Hz,
largest gap 1.86 ms, no failures). The timing figures of every run below
were inside the limits (largest gap 1.99 ms, no read or write failure).

| Run | Level | What was done | Elbow after the release | PD request there |
|---|---|---|---|---|
| `e1-hold-l1` | 1 | Hold, hands off, 19 s | Within one count | Ripple only |
| `e2-nudge-l1` | 1 | Pushed 20.7 deg down in four steps | Stayed (20.5 deg) | 0.22 Nm |
| `e2-nudge-l1-5` | 1 | Pushed 13.5 deg down | Stayed (13.5 deg) | 0.14 Nm |
| `e5-hold-l2-6` | 2 | 2.6 s hands off, then pushed 4.3 deg down | Stayed (4.1 deg) | 0.07 Nm |
| `e6-nudge-l2` | 2 | Pushed 21.4 deg down | Stayed (21.1 deg) | 0.37 Nm |
| `e6-nudge-l2-up` | 2 | Lifted 21.4 deg | Stayed (21.2 deg) | 0.37 Nm |
| `e9-nudge-l3` | 3 | 5.5 s hands off, then pushed 20 deg down | Stayed (19.9 deg) | 0.50 Nm (the cap, for 8 s) |

**The elbow never came back.** With the elbow bent by about a right angle
(1.2 to 1.3 Nm of gravity support requested), the tested commands did not
start a return: 0.37 Nm requested with the elbow resting at about 109
degrees of bend (level 2, lifting) and at about 71 degrees (level 2,
lowering), and 0.50 Nm at about 115 degrees (level 3, lifting). The
current followed the request in each case, and the downstream current
clamp and position gate did not act.

What this does and does not establish (corrected after the reviewer's
reading of the logs):

- Static friction is the leading explanation, but the elbow's breakaway
  torque is not measured. The figures are feedback requests in model units
  on top of the gravity term; no output torque was measured.
- The two directions were tested from different resting postures, so a
  gravity-model bias that differs between them is not excluded. One
  direction alone bounds the friction from below by half the request only
  (the float also holds the joint where it is left).
- The cap was not the only limit. At level 3 the uncapped request at 19.9
  degrees is 0.52 Nm, so a higher cap alone would have added 0.02 Nm; at
  level 2 the cap never acted. A stiffer level, not only a higher cap, is
  what a return would need.

Under this ladder the elbow is held where it is left and the PD adds its
ripple. The wrist returned at every level in its sittings because a twist
of 6 degrees at its level 1 (0.12 Nm) already moves it.

**What the runs do show:** at rest and after every push the elbow was
quiet at all three levels. The position stayed within one encoder count,
and no line above 1 mNm appeared in the PD torque between 3 and 6 Hz or
between 10 and 16 Hz. The ripple at rest was broadband and grew with the
level as budgeted:

| Level | `Kd` [Nm s/rad] | Pulse per count | Standard deviation at rest |
|---|---|---|---|
| 1 | 0.15 | 0.059 Nm | 16 mNm |
| 2 | 0.20 | 0.079 Nm | 17 to 34 mNm |
| 3 | 0.25 | 0.096 Nm | 48 mNm |

**What they do not show:** how the PD damps a real return. The joint never
moved back, so there was no recovery swing to judge, and the question the
planted 4.5 Hz mode raises in simulation is still open for the elbow.

**The motion stop tripped once, as designed.** In `e2-nudge-l1` the
floating forearm twist was turned about 6 degrees by the pushes, wandered,
then ran away from its balance point (the wrist was bent 32 degrees) and
passed 30 degrees from the release posture at about 0.95 rad/s, 15.5 s
after the marker. The run ended by the verified shutdown with the tripping
sample as the log's last row. In two later runs the forearm twist was
still turning at the release marker and travelled 20 degrees afterwards
without reaching the limit.

**Startup failures.** After that motion stop, seven of the next nine
launches failed before the control loop started: three with `P-gain write
failed` (servo IDs 2, 3 and 7) during activation and four with `mode
switch failed mid-sequence; release confirmed`. Every one was the first
exchange with a servo after an operating-mode write, and the three
launches that followed a failed P-gain write (the servos were then already
in position mode, so that write changed nothing) all passed activation. A
read-only
dump of all eight servos showed no hardware error, 11.6 to 12.0 V, 33 to
38 degrees C. After the servos were switched off and on, four launches in
a row worked. The cause is not identified: the messages of that day did
not say whether the servo was silent or answered with an error (they do
now, see the usage page). The arm was limp and verified after every
failure.

The logs, with the failed attempts, are in the data archive under
`near1k-s5-20261201/` ([manifest](data-archive.md)).

## The breakaway probe (after the elbow sitting)

The elbow sitting showed that feedback requests up to 0.5 Nm did not start
a return, and nothing more: how much torque the elbow needs to break away
was not measured. The reviewer's order of work, which this section
follows: measure that first, in both directions from one posture; model
sticking and sliding separately in the simulation; choose a stiffer ladder
only then.

### What it does

`x7_pd --joint elbow --loop reply --breakaway positive|negative` runs the
float with no PD on any joint. After the release marker, hands off:

1. **Entry condition.** The staircase starts only after every arm joint
   has stayed within 2 encoder counts for 2 s. The quietest hands-off
   record of 2026-12-01 stayed within 2 counts on every joint over any 2 s;
   releases left 3 to 12 counts of settling on the base and the upper-arm
   twist in the first seconds, and a forearm twist released while turning
   moved 220 counts in one second. Without that stillness inside 8 s the
   probe does not start and no bias is applied: a turning forearm changes
   the load on the elbow.
2. **Staircase.** A bias torque is added to the elbow's gravity term in the
   chosen direction: 0.025 Nm more every 0.5 s, up to the run's ceiling.
   The ceiling is 0.6 Nm unless `--breakaway-ceiling` gives another value
   (a whole number of steps), and never above 2.0 Nm: a request above that
   is capped at 2.0 Nm with a warning before the run, in the instructions
   and after the run. The owner's ladder (2026-12-01): the first runs at
   0.6 Nm, four 0.025 Nm steps beyond the 0.5 Nm request the elbow had
   already held hands off; then 0.8, 1.0 and so on in steps of 0.2 Nm up to
   2.0 Nm. The rule for raising it is the owner's operating rule, stated as
   what it is: a run that ended with no sustained displacement detected
   through its ceiling allows, on the owner's decision, a run at the next
   ceiling in that direction; an inconclusive run or one ended by the
   motion stop does not. The reviewer's reading of it (2026-12-01): an
   owner decision after each matched, completed ceiling run, taken after
   the currents, every joint's motion and the travel after the probe have
   been looked at; the reviewer's own confirmation covers 0.6 Nm only, and
   the 2.0 Nm maximum is a software cap, not a reviewed operating point.
   The program takes the ceiling of each run; the order is the run
   sheet's. At 2.0 Nm the
   staircase lasts 40 s and the elbow is asked for about 3.3 Nm in all
   (gravity term included), below where the current limiter acts.
3. **Detection.** The first time the elbow is 3 counts from its still
   position in the bias direction for 5 ms (one count is flicker), the bias
   is removed and the elbow floats again. The run reports the commanded
   level at that displacement's first sample, and the highest level held
   for its full 0.5 s with none detected.
4. **Other ends, bias removed, no result:** the same displacement against
   the bias; another arm joint more than 6 counts from its still position;
   the current limiter acting on the elbow's command. At the ceiling the
   run reports that no sustained displacement was detected through it, or,
   when a displacement was still waiting for its 5 ms at that moment, that
   it is inconclusive.

**The thresholds, exactly** (since 2026-12-02, see "The comparisons in
encoder counts" below). A joint's still position is the middle of the
band of whole counts it occupied over the still window, so it is a whole
or a half count. The comparisons are made in whole half-counts:

- still: a band of at most 2 counts over the window;
- detection (and its mirror against the bias): at least 2.5 counts from
  the still position, a sample exactly at 2.5 included. For a band of one
  or two counts that is two counts beyond the band's edge; for a joint
  that did not flicker, three counts from where it stood;
- another joint: more than 6.5 counts from its still position, a sample
  exactly at 6.5 not included. Since the trial described under "The
  upper-arm twist's own limit" below, the upper-arm twist alone may be
  up to 12.5 counts away when its still position is within 10 degrees of
  zero.

**What a result is, and is not** (the reviewer's reading, 2026-12-01). The
run observes the first commanded bias at which a sustained displacement
was detected, under this dwell and this threshold, in this posture. It
does not bracket the elbow's static friction to one step. A joint whose
friction is only just exceeded slides too slowly to reach three counts
within a level, so the detection can come a level late, and a run can
reach its ceiling with the joint having moved by less than the encoder
resolves. "None detected through 0.6 Nm" is therefore not a lower bound on
the friction. In the simulated cases the planted friction lay within two
steps below the detected level; that describes those cases only, and a
run on the arm establishes no such bound.

The motion stop runs as in every `x7_pd` run, with a limit of its own for
the probed joint: the run ends, arm limp, if the elbow is more than
**5 degrees** from the release posture, any other arm joint more than 30
degrees, or any arm joint faster than 2 rad/s.

One run observes one direction. Both directions are run from the same
arm posture, because a gravity-model error `b` on the elbow shifts the two
thresholds to `F_s - b` and `F_s + b`. Runs are combined only when they
match: `tools/breakaway.py` takes the first log as the reference and marks
another run as matched when its shoulder tilt, upper-arm twist, elbow,
forearm twist and wrist bend at the still position are each within
3 degrees of the reference's and its gravity term within 0.05 Nm (figures
fixed before the first sitting). The gravity tolerance is two staircase
steps wide, so the tool prints each combined run's actual gravity
difference next to its detected level: a one-step difference between two
runs is read against it. The log keeps the gravity term, the bias
and the goal and present current counts separately, and the release
posture next to the still position: the motion stop's 5 degrees are
measured from the release posture, and the arm can settle away from it
before the staircase. The tool reports each run's detected level, posture,
approach direction, currents and travel from both references; a run ended
by the motion stop is shown as such first and, like an inconclusive or an
unmatched run, is kept out of the per-direction summary.

### Sticking and sliding in the simulation

`SimArm` gained dry friction with the two states kept apart
(`static_friction8`, `kinetic_friction8`). A joint at rest is held by a
constraint torque solved in the coupled dynamics and stays exactly still
(velocity zero, position unchanged) while that torque is within the static
limit; beyond it the joint breaks away and slides against the kinetic
torque, and it is caught at rest again when its velocity returns to zero.
A term proportional to the sign of the velocity alone, zero at rest, would
not hold a joint still and would miss what the sitting showed. Its tests
(`sim_friction_test`) include the hold under residual torques up to the
limit, the slip beyond it, re-sticking, stick-slip under a spring with the
period and stroke of the analytic Coulomb oscillator, and a second joint
slipping under the reaction torque. Without the two options the simulated
arm's arithmetic is unchanged, bit for bit.

### Simulation (`breakaway_probe_sim_test`)

The probe on the simulated elbow in the 1 kHz regime (command dead time,
encoder quantization, the app's deferred engagement and motion stop), with
every arm joint held by its own friction:

| Case | Result |
|---|---|
| Static friction 0.31 and 0.81 Nm (each 0.010 Nm into a step), sliding friction equal to it and a tenth of it, light and heavy rotor, both directions | The first level above the planted value is the one detected in all 16 runs |
| Static friction 0.5745 Nm, half a millinewton-metre below a level | Detected one level late, at 0.600 Nm; the level reported as held had seen 0.5 mrad of motion, a third of a count |
| Static friction 0.5995 Nm, half a millinewton-metre below the 0.6 Nm ceiling | `ceiling`, with the joint having slid 0.03 degrees unseen |
| A displacement that begins 2 ms before the staircase ends (unit test) | `inconclusive`, bias removed on schedule |
| A gravity-model error of +0.12 and -0.20 Nm on the elbow | The two directions detect at the first level above `F_s - b` and `F_s + b` |
| One-count flicker, missed feedback ticks, three cycles of dead time, and all three together | The same interval |
| Static friction above the ceiling, at the default 0.6 Nm and at the 2.0 Nm maximum | `ceiling`, the elbow exactly still |
| A breakaway just below the maximum (static 1.96 Nm, ceiling 2.0 Nm) | Found on the level before the last; travel as in the table below, and the 5-degree stop for the lowest sliding friction on the light rotor |
| A forearm twist that keeps turning | The probe does not start; no bias |
| The forearm twist turned during the staircase; the elbow pushed against the bias | Ended without a measurement, bias removed |

**How far the elbow travels after the onset** depends on the sliding
friction, which is not known:

| Sliding friction | Largest true travel after the onset | At a 1.96 Nm breakaway |
|---|---|---|
| Equal to the static value | 0.3 degrees | 0.2 degrees |
| 0.3 of it | 1.9 degrees | 1.7 degrees |
| 0.1 of it | 4.8 degrees | 4.3 degrees on the heavy rotor; the 5-degree stop on the light one |

**The abrupt release is not excluded.** If the gravity error left on the
elbow exceeds its sliding friction, the elbow does not stop by itself once
it is loose: in that simulated case (0.56 Nm static, 0.06 Nm sliding,
0.2 Nm of error) the motion stop ended the run at its 5-degree limit, 0.1
to 0.2 s after the onset, with the elbow at 0.6 to 0.9 rad/s. On the arm
the forearm then drops into the operator's hand. The elbow moved by hand
under the float has always stayed where it was left, which argues against
that case; it is an argument, not a measurement.

Not in this simulation: gear flexibility, backlash, friction that depends
on dwell time, load or temperature, and presliding displacement. A pass is
necessary, never sufficient.

### On the arm (2026-12-01, sitting 6)

Ten launches of the probe on the elbow, one at a time, after a 60 s
torque-off timing probe (999.8 Hz in the lowest 10 s window, largest gap
2.36 ms, no failure). Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps,
vendor calibration, hands off from the release marker.

**The planned comparison at one posture was not possible.** The run sheet
asked for every run at the first run's posture, within 3 degrees on five
joints. Once the arm has gone limp at the end of a run, the operator
cannot bring it back to the same posture by hand: the second run was off
by 8 to 13 degrees on three joints. On the owner's decision the sitting
went on with every run as an observation at its own recorded posture, and
the ceiling was raised by his rule (after a completed run with none
detected, in that direction). No two runs match, so no pair of directions
was combined. A staircase climbs from zero in every run, so a run at a
higher ceiling passes through the lower levels again at its own posture.

| Run | Direction | Ceiling [Nm] | Elbow [deg] | Shoulder tilt [deg] | Gravity term [Nm] | Outcome | Elbow afterwards |
|---|---|---|---|---|---|---|---|
| `b1-pos-06` | positive | 0.6 | -94.6 | +30.3 | 1.172 | None detected through 0.600 | Within one count |
| `b2-neg-06` | negative | 0.6 | -102.8 | +31.7 | 1.219 | None detected through 0.600 | Within one count |
| `b7-pos-08` | positive | 0.8 | -106.6 | +32.0 | 1.246 | None detected through 0.800 | Within one count |
| `b8-neg-08` | negative | 0.8 | -96.7 | +31.3 | 1.177 | Detected at 0.525 (none through 0.500) | 2 counts (0.18 degrees), stayed |
| `b8-neg-08-2` | negative | 0.8 | -84.2 | +31.0 | 1.031 | Detected at 0.525 (none through 0.500) | 4 counts (0.35 degrees), stayed |
| `b9-pos-10` | positive | 1.0 | -108.9 | +44.2 | 1.174 | Detected at 0.925 (none through 0.900) | 9 counts (0.79 degrees), stayed |
| `b9-pos-10-2` | positive | 1.0 | -135.8 | +37.1 | 1.280 | Detected at 0.625 (none through 0.600) | 4 counts (0.35 degrees), stayed |
| `b9-pos-10-3` | positive | 1.0 | | | | Void: no release marker within 8 s | |
| `b9-pos-10-4` | positive | 1.0 | | | | No result: the motion stop, 0.53 s after the marker | |
| `b9-pos-10-5` | positive | 1.0 | -125.8 | +27.6 | 1.279 | Detected at 0.925 (none through 0.900) | 5 counts (0.44 degrees), stayed |

In the positive direction of joint 3 the bias lifts the forearm in these
postures; in the negative direction it works downward. The wrist was bent
by 37 to 50 degrees in every run, and the forearm twist stood anywhere
between -12 and +92 degrees.

**What the runs show, as observations under this dwell and threshold:**

- **None of the eight staircases that produced an outcome detected a
  sustained displacement through 0.500 Nm**, in either direction. This is
  the firmest statement the sitting supports (the reviewer's reading).
- A sustained displacement was first detected at 0.525 Nm of downward bias
  (twice) and at 0.625 and 0.925 Nm (twice) of lifting bias. One downward
  run reached 0.6 Nm with none detected, and lifting runs reached 0.6 and
  0.8 Nm with none detected. The level therefore varies by 0.1 Nm or more
  downward and by 0.3 Nm upward between runs whose posture, approach side
  and history all differ. These are not friction values.
- The current followed the request on every level (median goal and present
  counts equal within one count), and neither the current clamp nor the
  position gate acted on the elbow.
- **Before some detections the reading changes by less than the
  threshold.** In `b8-neg-08` the position drifted by about one count over
  the last four levels; in `b9-pos-10-5` by two counts from 0.3 Nm on. In
  `b8-neg-08-2` and `b9-pos-10-2` there was no drift before the slip. A
  slow creep would look like this, and so would encoder flicker or a small
  elastic displacement: at one or two counts the log cannot tell them
  apart.
- **After a detection the elbow moved 0.2 to 0.8 degrees and was at rest
  again at once** (within 40 ms of the bias removal in `b9-pos-10`, peak
  speed 0.19 rad/s). It never came back when the bias was gone. No run
  came near the 5-degree stop, and the abrupt release was not seen.
- The downward detections are lower than the upward ones. A gravity term
  that supports the elbow too little would give that picture, and so would
  a friction that depends on the direction or on the posture. The runs do
  not separate these.
- The forearm twist rolled by itself right after the release in three
  runs (2.7 and 4.4 degrees, then still, in `b1-pos-06` and `b7-pos-08`;
  30.1 degrees in half a second in `b9-pos-10-4`, where the motion stop
  ended the run before any bias).

For the elbow PD this agrees with the sitting before: a feedback request
of 0.5 Nm is at or below the bias at which a displacement was first
detected in these postures, in either direction. That explains why the
earlier cap was a poor basis for expecting a return. It does not select a
new gain or cap.

**How far the runs above 0.6 Nm count** (the reviewer's reading). The
0.8 and 1.0 Nm runs are exploratory observations: passing through 0.6 Nm
again at a new posture is evidence for that run only and does not
reproduce the matched, reviewed condition for raising a ceiling. Across
every pair of settled runs the closest two still differ by 9.8 degrees on
a joint and by 0.070 Nm of gravity term. The launch right after the
motion stop of `b9-pos-10-4` skipped the pause agreed for exactly that
event; the report after every run is to be restored before any paired
sitting.

**A stop by the 10 ms feedback limit.** `b8-neg-08-2` ended 1.2 s after
its detection: the control thread did not start its next read until
11.7 ms after its last write, the arm refused to send a read that late
(limit 10 ms), and the verified shutdown released the arm, which fell
limp with the operator's hands off. No read or write had failed, every
other interval of the run was within 1.2 ms, and the host journal shows
nothing at that moment; the cause of the stall is not known. It is the
first stop of this kind recorded in the torque-on sittings on this loop. The
owner's position after it: a short gap of this kind should be warned
about and survived under a longer limit, and no stop should switch the
torque off under a moving arm. Both were put to the reviewer.

**The reviewer's reading of the stall** (2026-12-01), which sets the next
steps and changes nothing on the arm yet:

- The 10 ms rule stays for powered runs while any change is designed and
  tested.
- A limited change is worth designing for the float and the probe: a
  bounded chance to get fresh feedback after one isolated gap, with the
  age check kept immediately before every command. Today one setting
  governs the read's admission, the late sample and the stale command, and
  the runner limits the sample interval separately; raising that one
  setting would relax more than the event calls for. The gap is to be
  logged even when no sample follows, and a timing violation stays visible
  in the run's verdict even when the arm stays supported.
- What a gap costs depends on the phase. Here the last current was the
  gravity term alone; during a staircase it holds the bias, during a PD
  recovery possibly a large correction, and the host checks neither the
  5-degree limit nor the detection meanwhile. A staircase interrupted by a
  gap is to be invalidated, its bias removed with the first fresh command,
  and the arm settled before another attempt; a detection completed before
  the gap is kept with the fault attached. The 100 Hz float does not show
  what the probe or a PD tolerates.
- The longer limit is to come from motion and timing evidence: pauses
  injected after a write and between a read and its write, with the
  gravity term alone and with the largest bias under review, single and
  repeated, the displacement and speed measured until fresh feedback
  returns, and the packets actually sent checked on the emulator. The
  80 ms transport allowance and the 100 ms servo watchdog are about
  communication, not about how long a frozen current is acceptable.
- Keeping the gravity support at a stop is a recovery state on a healthy
  host and bus, not a brake: it needs a bounded exit, an explicit handover
  to the operator, and an immediate escalation when the motion continues,
  the feedback ages or a write fails. `b9-pos-10-4` is the counterexample
  to using it as a general motion stop: the forearm twist rolled 30
  degrees under exactly that command regime.
- The damping on seven joints and the catch in position mode are
  deferred. The servo manual's watchdog example is in velocity mode and
  does not establish a load-bearing hold in current mode on this arm; and
  because reads feed the servo watchdog and the reply loop checks its
  deadman from its own step, the two timers are not independent during a
  frozen host.
- No software keeps the arm up through a frozen host, a lost bus or a
  power loss. If a drop is unacceptable, the experiment needs a physical
  support or catch that does not depend on a person reacting.

**Two logs did not pass `check_float_log.py --pd` as it stood on the day
of the sitting**, for reasons outside the probe's rules:

- `b8-neg-08-2`: the checker requires a counted read failure behind an end
  of `read_failed`, and this stop had none (the read was never sent). The
  footer records the arm's own reason (`stop=feedback_gap`).
- `b7-pos-08`: at the second row, two seconds before the release marker,
  the logged reference is the first row's elbow position. The first two
  samples of a run carry the same run time, the controller treats the
  second as a repeated sample and holds its output, and here the elbow was
  one count further (the operator was still placing the arm). No feedback
  torque exists before the marker.

Both rules were then corrected narrowly, as the reviewer asked, and all
ten logs of the sitting validate with the checker unmodified otherwise:

- an end of `read_failed` with no failed read is accepted only behind the
  arm stop `feedback_gap` (the read that was never sent);
- on the second row alone, and only when it repeats the first row's
  control time of zero, the reference must be the first row's and the
  request must repeat the first row's on every joint; the zero-feedback
  checks before the marker are unchanged.

The reviewer found a third defect: `tools/breakaway.py`, given
`b8-neg-08-2` alone, listed its detection as included without a word
about the stop that ended the run. The tool now reads how the control
loop ended: such a run starts with a `*** LOOP STOP` line, keeps and
shows its detection, and is excluded from any combination pending review
(`--include-stopped` does not put it back). The emulator test carries
synthetic copies of both checker cases with their refused variants (the
emulator cannot place such a stall or move a joint between the first two
samples), and the tool's tests the loop-stop case; the logs themselves
stay in the archive and were rerun from there.

### Both directions in one launch (after sitting 6)

Sitting 6 could not compare the two directions: once a run is over the arm
is limp, and it cannot be brought back to the same posture by hand. The
probe therefore gained a second leg (`--breakaway positive-negative` or
`negative-positive`, `apps/gravity/breakaway_sequence.hpp`): the arm keeps
floating on its gravity term between the two staircases and is never
placed twice. Nothing of this has run on the arm, and the reviewer's
confirmation of the probe (0.6 Nm, one direction) does not cover it yet.

**What it does.**

- **Leg 1** is the one-direction probe, unchanged.
- **Leg 2** starts in the sample that ended leg 1 with a detection or at
  its ceiling, in the other direction, as a probe of its own: a fresh
  still window (the whole arm within 2 counts for 2 s, within 8 s of leg
  1's end), its own still position, its own staircase from zero.
- **The posture check.** Leg 2's staircase starts only if joints 1 to 5
  (shoulder tilt, upper-arm twist, elbow, forearm twist, wrist bend) stand
  within 3 degrees of leg 1's still posture and the elbow's gravity term
  is within 0.05 Nm of leg 1's: the tolerances fixed before sitting 6 for
  combining two runs. Otherwise leg 2 ends as `posture_changed`, with no
  bias, and the log names the joint and the amount.
- **Every other end of leg 1** (not still, moved against the bias, another
  joint moved, inconclusive, the limiter, the motion stop) ends the probe:
  there is no leg 2.
- **The stops are unchanged.** The motion stop anchors at the release
  posture for the whole launch (5 degrees on the elbow, 30 degrees on the
  others, 2 rad/s): the 5 degrees are the largest displacement from the
  release posture, over both legs. They are not a distance travelled and
  not a bound on the travel after the torque is off. The 10 ms feedback
  rule and the torque-off shutdown are as before.
- **The windows.** The ceiling applies to each leg. The default window is
  two settling deadlines, two staircases and 2 s (at least 40 s): 42 s at
  0.6 Nm and 50 s at 0.8 Nm, the reviewed maximum. A higher ceiling fits
  only with an explicit window of at most 50 s and a warning that the
  second staircase may be cut short.

**What a pair is, and is not.** Each leg reports what a one-direction run
reports: the first commanded bias at which a sustained displacement was
detected. Two such levels at one posture are not a friction and a gravity
error by themselves. Leg 2 starts from a joint leg 1 may have moved (the
excursion and the side leg 2's still position was approached from are in
the record), the friction after a slip need not be the friction before it,
and the order of the two directions is to be alternated across launches.

**Leg 1's travel after its end** is recorded until leg 2's staircase
begins, and through the run's end when it never does. A motion stop that
trips while leg 2 is still waiting therefore shows in leg 1's record with
its tripping sample.

**Simulation (`breakaway_sequence_sim_test`)**, wired as the app, the
elbow with dry friction in the 1 kHz regime:

| Case | Result |
|---|---|
| Static friction 0.5625 Nm, gravity error 0, +0.1 and -0.2 Nm, sliding friction equal to the static value and half of it, either direction first | Each leg detects at the first level above `F - b` or `F + b`, whichever goes first; no bias reaches the elbow between the staircases; leg 2 measures from where leg 1 left the elbow |
| One direction beyond the 0.6 Nm ceiling (`F + b` = 0.7625 Nm), the other within it | Leg 1 `ceiling`, then leg 2 detects (and the reverse order) |
| A 0.3 Nm ceiling, below what either direction needs | Two `ceiling` results, the elbow untouched |
| The forearm twist pushed between the legs (11.5 degrees of roll) | Leg 2 `posture_changed`, no bias |
| The abrupt release in leg 1 (gravity error above the sliding friction) | The 5-degree motion stop while leg 2 waits; leg 2 never applies a bias |
| One-count flicker, missed feedback ticks, three cycles of dead time | The same two levels |

In this simulation the mean and the half-difference of the two levels
return the planted friction and error to a step, because the friction
there is two constants. That is a property of the simulation, not a claim
about the arm.

**Emulator (`x7_pd_breakaway_smoke`).** Launched runs against the pty
emulator, each log recomputed by `check_float_log.py --pd` from its rows
(both legs, the posture check, both summaries): both ceilings in either
order, a detection in both legs (the emulated elbow carried out and back),
a first leg that ended without a completed observation, the forearm twist
moved 4 degrees between the legs, a second leg that is never still, and
the motion stop while the second leg waits. Eighteen tampered copies of
those logs are refused, and logs of the earlier one-direction format
validate as before.

**Not covered.** A two-direction run on the arm; a ceiling above 0.8 Nm
in a launched run; `inconclusive` and a moved other joint in a launched
two-direction run (unit and simulation tests only); the limiter clamping
during a two-direction run. One known edge is conservative: a limiter
flag on the very last biased command of leg 1 is seen one sample after
leg 1's end and ends leg 2 while it waits, with leg 1's result left as
it was.

**The reviewer's reading** (2026-12-01, at `bfcd58d`): he supports a
paired sitting at the 0.6 Nm ceiling, each launch reviewed before the
next, the cushion checked against the posture chosen for the launch. The
single release anchor, a leg 2 after a detection in leg 1, leg 1's travel
record through the handoff and the unchanged time limits stand. A
detection in one direction with a completed ceiling in the other is
already a within-posture result. Two findings, both in the report tool
and both fixed there (the app is unchanged):

- **A limiter flag on a leg's last biased command left a pair marked
  valid.** The app acts on such a flag one sample later; after the last
  command of leg 2 no leg is running, so nothing happened, and the tool
  printed the pair's mean and half-difference. The tool now reads the
  applied records itself: a leg with a clamped or gated biased command is
  flagged with a `*** LIMITER` line, its result kept and shown, and
  excluded from every combination pending review; the launch gives no
  pair. The same holds for a one-direction log. The emulator test carries
  the reviewer's reproduction (a copy of the two-detection log with that
  flag set), and the tool's tests the leg 1, gate and one-direction
  variants. Until a launch has been through the tool, the rule is his:
  zero clamp and gate counts on the elbow before a pair or a ceiling
  result is accepted.
- **Leg 2's approach side could come from before leg 1.** The search for
  the last position 10 counts away ran over the whole launch, so with a
  slip of a few counts (2 to 9 in sitting 6) it found the operator's
  placement. It now runs only from the start of leg 1's staircase and
  reports "unresolved" when the elbow never was that far in that time;
  the signed difference of the two settled positions is reported as the
  observed inter-leg displacement.

**Before a paired 0.8 Nm launch** he wants reviewed 0.6 Nm launches in
both orders (both legs with a detection or a completed ceiling, the
posture check passing, the current following the command, clean motion
and timing records), the full 50 s window exercised through the app on
the emulator, and the limiter case in the reporting regressions (done).
The ceiling is shared by both directions, and under the owner's ladder
only a direction that reached 0.6 Nm with nothing detected has earned the
next rung: for the other one he would use the one-direction probe at
0.8 Nm or give the paired mode a ceiling per direction (not built).

### On the arm (2026-12-02, sitting 7)

Seven launches of the two-direction probe on the elbow, one at a time,
after a 60 s torque-off timing probe (1000.0 Hz in the lowest 10 s
window, largest gap 1.13 ms, no failure). Reply-paced loop, SCHED_FIFO 80
on CPU 3, 4 Mbps, vendor calibration, hands off from the release marker,
`x7_pd` as reviewed at `bfcd58d`. The operator placed the arm once per
launch; no posture was reproduced by hand. The owner raised the ceiling
to 0.8 Nm after the two 0.6 Nm launches, in which both directions had
reached 0.6 Nm with none detected.

| Launch | Order | Ceiling [Nm] | Elbow [deg] | Shoulder tilt [deg] | Gravity term [Nm] | Positive (lifting) | Negative (downward) | Inter-leg displacement [deg] |
|---|---|---|---|---|---|---|---|---|
| `two1-pn-06` | positive first | 0.6 | -102.8 | +31.0 | 1.255 | None through 0.600 | None through 0.600 | 0.00 |
| `two2-np-06` | negative first | 0.6 | -109.3 | +32.9 | 1.286 | None through 0.600 | None through 0.600 | 0.00 |
| `two3-pn-08` | positive first | 0.8 | | | | No result: the motion stop, 3.27 s after the marker | | |
| `two3-pn-08-2` | positive first | 0.8 | -118.1 | +38.8 | 1.301 | None through 0.800 | Detected at 0.725 (none through 0.700) | 0.00 |
| `two4-np-08` | negative first | 0.8 | -118.0 | +36.7 | 1.308 | None through 0.800 | Detected at 0.700 (none through 0.675) | -0.22 |
| `two5-pn-08` | positive first | 0.8 | -87.9 | +42.1 | 0.942 | Detected at 0.675 (none through 0.650); see below | Detected at 0.500 (none through 0.475) | +0.40 |
| `two6-np-08` | negative first | 0.8 | -88.0 | +39.9 | 0.976 | Detected at 0.650 (none through 0.625) | Detected at 0.575 (none through 0.550) | -0.26 |

In every completed launch the posture check between the two staircases
passed (largest difference 0.88 degrees, on the upper-arm twist, and
0.007 Nm of gravity term), neither the current clamp nor the position
gate acted on any joint, the median goal and present currents of the
elbow agreed within one count on the last levels, the loop ran at
1000.03 to 1000.04 Hz with a largest interval of 1.19 ms and no read or
write failure, and no console line was dropped. The elbow stayed within
0.53 degrees of its release posture (5 degrees allowed). The wrist was
within 7 degrees of straight and the forearm twist within 10 degrees of
zero in the completed launches.

**What the launches show, as observations under this dwell and
threshold:**

- **With the forearm near level** (71 to 81 degrees from vertical, a
  gravity term of 1.26 to 1.31 Nm) neither direction showed a detection
  through 0.6 Nm. At 0.8 Nm the downward direction was detected at 0.700
  and 0.725 Nm, in either order, and the lifting direction not through
  0.8 Nm, in either order. That is a detection and a completed ceiling at
  one posture, not a pair.
- **With the forearm raised to about 45 degrees from vertical** (a
  gravity term of 0.94 to 0.98 Nm) both directions were detected in both
  launches: the first pairs. The tool's figures are a mean of 0.59 and
  0.61 Nm and a half-difference of +0.09 and +0.04 Nm (lifting the
  higher one). They are not a friction and a gravity error by themselves.
- **The lifting figure of `two5-pn-08` is not where the elbow first
  moved.** During the 0.375 Nm level the elbow stepped 2.7 counts
  (0.24 degrees, measured from its mean over the last still second)
  along the bias and stayed there for eleven more levels; the probe
  reported the detection at 0.675 Nm. As first recorded, this bullet
  said the elbow stood "just under the 3-count threshold". The review
  showed that it stood exactly on the detector's threshold, and that the
  comparison then fell on the "not detected" side by floating-point
  rounding: see "The comparisons in encoder counts" below. Smaller displacements came before other
  detections as well: 0.6 to 1.0 counts from 0.625 Nm on in the downward leg of
  `two3-pn-08-2` (detected at 0.725), 0.7 to 0.9 counts from 0.425 Nm on
  in the downward leg of `two5-pn-08` (detected at 0.500). The downward
  legs of `two4-np-08` and `two6-np-08` had none (0.2 counts or less on
  the last level before). Legs that reached their ceiling drifted by up
  to 0.6 counts along the bias.
- **Every detection was a slow, small displacement**: 0.31 to
  0.48 degrees from the still position at the furthest (2.5 to 4.5
  counts where it came to rest), at a servo speed of at most 0.05 rad/s,
  and no further than about a count once the bias was removed. The elbow
  never came back afterwards.
- **In the two pairs the direction that ran second was detected lower
  than the same direction run first** (lifting 0.675 first, 0.650
  second; downward 0.575 first, 0.500 second). With one launch per
  order, a gravity term 0.034 Nm apart and the sub-threshold step above,
  this is an observation and no more.
- **The levels are lower at the lighter load**: downward 0.500 and
  0.575 Nm at 0.94 to 0.98 Nm of gravity term against 0.700 and 0.725 Nm
  at 1.30 to 1.31 Nm; lifting 0.650 and 0.675 Nm against none through
  0.8 Nm. Two posture groups and the runs of sitting 6, where the
  downward levels order the same way, do not separate the load from the
  joint angle.

**The forearm twist rolls on when it is already turning.** In
`two3-pn-08` it was turning at 5 degrees per second at the marker, kept
that speed, sped up and reached the 30-degree stop 3.27 s later, before
any bias. Over the sixteen released runs of sittings 6 and 7 it
travelled after the release in the four runs in which it was turning at
the marker (5 to 60 degrees per second) and stayed within two counts in
the twelve in which it was at rest, the wrist bent by 50 degrees in six
of those. The wrist angle is therefore not what decides it. The launch after
this motion stop followed without the report agreed for that event, as
in sitting 6.

**The upper-arm twist against the other-joint limit.** A staircase ends
when another arm joint is more than 6.5 counts from its still value. In
`two1-pn-06` the upper-arm twist crept to exactly 6.5 counts at 0.25 Nm
of bias and went back to 3; in `two4-np-08` it crept to 6.0 counts by
0.4 Nm and stood there for the remaining 6 s of the staircase. Neither
ended a staircase; the elbow reading did not change with it. The owner,
who watched it, calls the motion a very slight flicker and the limit too
strict. The rule is unchanged and the question is with the reviewer.

**The checker and the printed digits.** `check_float_log.py --pd`
accepts every log of the sitting. Where a recomputed comparison falls
exactly on a threshold at the six printed decimals it tries both
outcomes and keeps those the log's own columns agree with: 69, 14, 4524
and 19 rows in `two1-pn-06`, `two3-pn-08-2`, `two5-pn-08` and
`two6-np-08`, none in the others. (As first recorded this said the rows
were not judged, which overstates it. The reviewer traced the 69 rows of
`two1-pn-06` to the upper-arm twist standing exactly 6.5 counts from its
still position.)

**Not reached.** A pair with the forearm near level: the lifting
direction needs more than 0.8 Nm there, and two staircases above 0.8 Nm
do not fit the reviewed 50 s window. A repeat of either pair. The
cushion under the arm was not checked against each posture: the owner
states that it covers enough of the workspace and takes that
responsibility.

### The comparisons in encoder counts (after sitting 7)

**What the review of sitting 7 found** (reviewer, 2026-12-02, confirmed
from the log). The probe compared positions in floating-point radians. A
still position is the middle of a band of whole counts, so it can be a
half count, and a sample can then stand exactly on a threshold. In the
lifting staircase of `two5-pn-08` the elbow's still position was a half
count; at the 0.375 Nm level the elbow went to exactly 2.5 counts from
it, the detection threshold, and stood there. The comparison fell on the
"not detected" side by rounding, for eleven levels, until the elbow moved
one count further at 0.675 Nm.

How arbitrary that side was: computed for every position of the encoder
with a one-count still band, the old comparison reads the 2.5-count tie
as detected at 1206 positions and as not detected at 2883, and the
6.5-count tie of another joint as "moved" at 1901 and as "not moved" at
2188. The upper-arm twist of `two1-pn-06` stood exactly on that second
tie for 69 samples; the staircase went on, and could as well have ended.

**What the figures of `two5-pn-08` are now.** 0.675 Nm is what the run
did, and stays its logged result. 0.375 Nm is the first level at which
the same rule, applied in counts to the same rows, is met. Neither is
the torque at which the elbow began to slide. The 0.375 Nm must not be
put into the pair in place of 0.675 Nm: the bias would have been removed
there, and the second staircase would have started from another state.
The pair of `two5-pn-08` is therefore not read as a pair. Of the twelve
completed staircases of the sitting this is the only one whose result
changes under the count rule; in five staircases of sittings 6 and 7 the
rule is met 3 to 11 ms earlier within the same level.

**The change.** `BreakawayProbe` turns every sample into a whole count
(from the joint's first sample after the probe's start) and compares in
whole half-counts, where the samples and the middle of the band are both
exact. Each tie has one side, stated under "What it does" above: the
detection includes its tie (as the code already wrote it, `>=`), the
other-joint limit excludes its tie (`>`), and the still band is whole
counts. The posture check between two staircases and the travel after
the end stay in radians. A log written by the changed probe ends its
`# probe:` line with `compare=counts`; a log without the key is from
before.

**The report tool** (`tools/breakaway.py`) now prints, per staircase,
the shift of the elbow per level in counts from the still position (the
detector's own reference): the mean, the largest shift held for 5 ms,
and the longest time at one count or more. It names the first level at
which one count was held beside the logged result, which tells an
isolated count, a shifted plateau and continued travel apart. For a log
without `compare=counts` it also replays the count rule on the rows and,
where the level differs, says so beside the logged result, under the
pair and in the combined detections, without changing any figure.

**The owner's decisions after the review** (2026-12-02), where his view
and the reviewer's differ:

- The reviewer asks that the cushion be verified along the arm's drop
  path before any ceiling above 0.8 Nm. The owner's decision stands: no
  check per posture (it cannot be done by hand), and a drop outside the
  cushion is his responsibility.
- The reviewer asks that a motion stop end the launches until the
  stopped log has been reviewed. The owner's rule: when he knows the
  cause of the stop he may launch again at once, and the two logs are
  analysed together; he pauses when the cause is unclear to him.
- The reviewer keeps the limit of 6 counts on the other joints. The
  owner asked for a wider one on the upper-arm twist (12 counts), and
  the data below went to the reviewer with that request. The reviewer's
  answer: the load argument is credible, but he keeps 6 for the repeat
  sitting, so that it has one deliberate change, the count rule; neither
  near-limit staircase was lost, and the count rule now always allows
  the 6.5-count tie that was seen. The owner then decided to keep 6 for
  the repeat sitting. A later setting of 12 would allow up to 12.5
  counts under the rule's convention.

**The other joints during the twenty staircases of sittings 6 and 7.**
Largest distance from the still position, in counts, and the range of
the elbow's gravity term over the staircase:

| Staircases | Upper-arm twist | Every other joint | Gravity term range |
|---|---|---|---|
| `two1-pn-06`, first | 6.5 | 0.5 or less | 1.4 mNm |
| `two4-np-08`, first | 6.0 | 1.5 or less | 1.3 mNm |
| the 8 others that reached their ceiling | 2.0 or less | 1.5 or less | 0.6 to 2.0 mNm |
| the 10 others with a detection | 2.0 or less | 1.5 or less | 1.1 to 7.2 mNm |

The gravity term's range is taken over every row that carries a nonzero
bias. (As first recorded the last row said 6.9 mNm, from the rows
between the staircase's first step and the probe's end; the reviewer's
recount over the biased rows gives 7.2 mNm, in `two5-pn-08`'s lifting
staircase.) One staircase step is 25 mNm. In the staircases with a
detection the larger ranges come from the elbow's own displacement. From
the model
(the elbow's gravity term follows 1.31 Nm times
`sin(tilt) cos(twist) cos(elbow) + cos(tilt) sin(elbow)` within 0.02 Nm
in these twenty staircases), at the postures used, with the twist within
6 degrees of zero: 12 counts of upper-arm twist change the elbow's load
by at most 0.5 mNm, and the 6.5 counts already allowed on the shoulder
tilt by up to 9 mNm. The same count limit therefore stands for very
different changes of load on different joints. The sensitivity to the
twist grows with the sine of the twist angle; at a twist of 90 degrees
12 counts could change the load by up to 24 mNm. The reviewer repeated
the comparison with the repository's full gravity model at the twenty
still postures: at most 0.57 mNm for 12 counts of upper-arm twist and
9.44 mNm for 6.5 counts of shoulder tilt.

**Verification of the change.**

- Unit (`breakaway_probe_test`, 7 new cases, 26 in all): each tie's side
  at every third position of the encoder (the onset tie and its mirror
  against the bias in both directions, the other-joint tie on both
  sides, a count more than it), the still band of two and of three
  counts, the shape of `two5-pn-08`'s lifting staircase (detected at
  0.375 Nm), and a floating-point residue on a position. Five of the
  seven fail against the comparison in radians. One earlier case fed the
  probe a continuous motion and bounded the time of the last window
  restart from the 2.5-count band in radians; it now feeds whole counts,
  as an encoder does, and asserts that time exactly.
- Simulation: `breakaway_probe_sim_test` and
  `breakaway_sequence_sim_test` pass unchanged (their encoder already
  reports whole counts).
- Emulator (`x7_pd_breakaway_smoke`): a launched run in which the elbow
  stands exactly 2.5 counts and the forearm twist exactly 6.5 counts from
  half-count still positions (detected on the elbow's first sample
  there; the staircase goes on under the forearm twist's tie); two
  synthetic copies with a tie taken the other way are refused; five
  tampered copies of the new key are refused. A log whose key is removed
  is checked by the earlier rules and is not refused for that alone. 19
  launched runs and 72 refused copies in all.
- `check_float_log.py --pd` recomputes a `compare=counts` log in counts
  and decides every position comparison; a position that is not a whole
  number of counts from the probe's first sample is refused. The 74 kept
  hardware logs get the same verdict text from the checker before and
  after the change (47 valid, 27 refused). Scratch copies of the sitting
  7 logs with the key added, which claims a rule they were not written
  under: `two5-pn-08` is refused at the sample where the count rule
  detects (the 0.375 Nm level), `two3-pn-08-2` and `two6-np-08` at ties
  a few milliseconds before their logged detection within the same
  level, and the four others are accepted, `two1-pn-06` with its 69
  samples on the other-joint tie among them.
- The full suite passes: 743 of 743 (`ctest -j4`, one run).

**The reviewer's reading of the change** (2026-12-02, at `1ab67a0`).
The count rule is the one he recommended, and he verified the three
boundaries. His own replay of the earlier detections with the feedback
time stamps agrees: only the lifting staircase of `two5-pn-08` changes
level, and five other detections qualify 3 to 11 ms earlier within
their level. For a repeat he favours the raised-forearm posture that
gave both detections, both orders, the same dwell and posture criteria,
with order, approach, gravity term and inter-leg displacement kept with
each observation before anything is pooled. He confirms the software as
ready and gives no unconditional go for a powered sitting under the
owner's procedure (no cushion check for the chosen posture, a relaunch
after a motion stop whose cause the owner knows). The powered decision
is the owner's.

**Not covered.** A run on the arm under the count rule. Whether the
other legs' results would have differed in a run under the count rule is
known only for the detection rule on the logged rows: the replay does
not apply the other-joint or the against-the-bias rule, and a run that
ends earlier continues differently.

### On the arm (2026-12-02, sitting 8)

Seven launches of the two-direction probe under the count rule, one at
a time, after a 60 s torque-off timing probe (1000.0 Hz in the lowest
10 s window, largest gap 1.19 ms, no failure). Ceiling 0.8 Nm, limits
unchanged (6 counts on the other joints, the owner's decision for this
sitting), `x7_pd` as committed at `16a5ece`. Four launches repeated the
raised-forearm posture of sitting 7's two pairs, two per order; three
had the forearm near level. Every launch started after the report on
the one before it; the whole sitting took 14 minutes.

| Launch | Forearm from vertical [deg] | Order | Gravity term [Nm] | Positive (lifting) | Negative (downward) | Inter-leg displacement [deg] |
|---|---|---|---|---|---|---|
| `rep1-pn-08` | 49 | positive first | 0.996 | Detected at 0.525 (none through 0.500) | Detected at 0.525 (none through 0.500) | +0.26 |
| `rep2-np-08` | 48 | negative first | 0.981 | Detected at 0.650 (none through 0.625); 1.5 counts held from 0.525 | Detected at 0.525 (none through 0.500) | -0.26 |
| `rep3-pn-08` | 48 | positive first | 0.971 | Detected at 0.425 (none through 0.400) | Detected at 0.400 (none through 0.375) | +0.26 |
| `rep4-np-08` | 52 | negative first | 1.027 | Detected at 0.675 (none through 0.650); one count held from 0.475 | Detected at 0.650 (none through 0.625) | -0.31 |
| `rep5-pn-08` | 86 | positive first | 1.321 | None through 0.800 | Detected at 0.625 (none through 0.600) | 0.00 |
| `rep6-np-08` | 84 | negative first | 1.316 | No result: ended at 0.575 by the upper-arm twist | Detected at 0.700 (none through 0.675) | -0.26 |
| `rep6-np-08-2` | 82 | negative first | 1.311 | Detected at 0.725 (none through 0.700) | None through 0.800 | +0.04 |

In every launch `check_float_log.py --pd` recomputes the probe in counts
and accepts the log, the posture check between the staircases passed,
neither the current clamp nor the position gate acted on any joint, the
elbow's median goal and present currents agreed within one count on the
last levels, the loop ran at 1000.0 Hz with a largest interval of 1.14
to 1.21 ms and no read or write failure, and no console line was
dropped. The elbow stayed within 0.35 degrees of its release posture
(5 degrees allowed). No motion stop and no loop stop occurred.

**What the launches show, as observations under this dwell and
threshold:**

- **The count rule decided most detections.** In ten of the eleven
  detections the sustained displacement began with the elbow exactly 2.5
  counts from a half-count still position, the tie that the comparison
  in radians left to rounding; in nine it was still at 2.5 counts on the
  confirming sample, and in the downward staircase of `rep4-np-08` it
  had reached 3.5. The eleventh (the lifting staircase of `rep4-np-08`)
  began at 3 counts from a whole-count still position. (As first
  recorded this said ten were "confirmed" at exactly 2.5 counts; the
  reviewer's recount is the one given here.) The distance of the
  threshold from the still position therefore depends on the still
  band: 2.5 counts for a band of one count, 3 for a band of none or two.
  The elbow travelled 0.22 to 0.40 degrees at the furthest.
- **Within a launch the two directions were close** with the forearm
  raised: 0.525 and 0.525, 0.425 and 0.400, 0.675 and 0.650 Nm. In
  `rep2-np-08` they were 0.125 Nm apart (0.650 and 0.525 Nm), with the
  lifting staircase holding 1.5 counts from 0.525 Nm on.
- **Between launches the levels did not repeat.** At nearly one posture
  (forearm 48 to 52 degrees from vertical, 0.97 to 1.03 Nm of gravity
  term) the detections ranged from 0.400 to 0.675 Nm. The same order
  gave 0.525 and 0.425 Nm for lifting first, and 0.525 and 0.650 Nm for
  downward first. The lowest pair is at the lowest load and the highest
  at the highest, but the two between them do not follow the load.
  `rep1-pn-08` and `rep3-pn-08` are the strongest comparison (the
  reviewer's reading): the same order, and matched by the tolerances
  declared for combining runs (at most 2.64 degrees apart on the five
  matching joints, 0.024 Nm of gravity term). Lifting went from 0.525 to
  0.425 Nm and downward from 0.525 to 0.400 Nm, both directions together
  by four to five steps. That is launch-to-launch variation at the
  resolution the experiment defines as matched; it does not say whether
  placement history, dwell, load or something else causes it.
- **A lifting staircase crept before its detection when it ran second**
  (`rep2-np-08`, `rep4-np-08`: a count or more held for five and eight
  levels), and not when it ran first (`rep1-pn-08`, `rep3-pn-08`). Two
  launches per order.
- **With the forearm near level, the forearm angle and the modeled
  gravity term alone did not predict which direction was detected** (the
  reviewer's wording, in place of "neither direction is the harder one
  in general"). In `rep5-pn-08`, as in sitting 7's two near-level launches,
  the downward direction was detected (0.625 Nm; 0.700 and 0.725 Nm in
  sitting 7) and the lifting one not through 0.8 Nm, without ever
  holding more than half a count. In `rep6-np-08-2` it was the reverse:
  downward not through 0.8 Nm, never holding a count along the bias, and
  lifting detected at 0.725 Nm. The two launches differ in order, by 4
  degrees of elbow angle, 7 degrees of wrist bend and 0.01 Nm of gravity
  term, and are outside the posture-match tolerance. Sitting 7's reading
  that the lifting direction needs more than 0.8 Nm at this posture does
  not stand.

**The other-joint limit ended one staircase.** In the lifting staircase
of `rep6-np-08` the upper-arm twist crept from its still position
throughout: one count at the first level, 4 by 0.35 Nm, 6 by 0.55 Nm. A
single sample at 7 counts (6 again on the next) ended the staircase at
0.575 Nm; the rule has no hold time. The elbow had not held more than
half a count. What the record shows about that creep:

- it went on after the bias was removed, from 7 to 13 counts over the
  next 10 s, so the elbow's bias does not sustain it;
- the elbow's gravity term, averaged per level, moved by 0.1 mNm over
  the staircase, and its range over the biased rows was 0.7 mNm, as in
  the other near-level staircases of the sitting (0.4 to 1.2 mNm); one
  step is 25 mNm;
- in the downward staircase of the same launch, and in every other
  staircase of the sitting, the twist stayed within 1.5 counts.

Its cause is not known. The launch was repeated (`rep6-np-08-2`), where
the twist stayed within 1.5 counts.

**Not reached.** A second pair per order at one load: the four
raised-forearm launches span 0.06 Nm of gravity term. A lifting result
for `rep6-np-08`'s posture. Any ceiling above 0.8 Nm. The cushion was
not checked against a posture, by the owner's decision.

### The upper-arm twist's own limit (after sitting 8)

**The reviewer's reading of sitting 8** (2026-12-02). The count rule
works on the arm. A single "elbow breakaway torque" would be a poor
input to the PD design: around 0.4 to 0.7 Nm moved the elbow by a few
counts in some trials, and 0.8 Nm did not in others. The logs give a
range of commands to screen in simulation; they measure neither sliding
friction, nor the damping during a return, nor the cap needed to recover
from a given error. He advises against a PD cap of 0.8 Nm and against a
direction-dependent friction term taken from these pairs. The lost
lifting staircase of `rep6-np-08` stays "no result": neither the motion
after the bias was removed nor the quiet repeat says what it would have
given. As the next measurement he names the repeatability within one
condition at the same 0.8 Nm ceiling: one posture group, each order
repeated, the way the arm is placed and the rest before the bias kept
the same, the rest time and the servo temperature recorded, and the
per-level shifts kept.

**The trial he supports.** With `rep6-np-08` as the case that was
missing, he supports a narrow trial of the owner's request: 12 counts
for the upper-arm twist only, the strict comparison kept (exactly 12.5
counts allowed), only within a declared range of twist near zero, 6
counts everywhere else, the limit that applied recorded, the first
crossing of the earlier limit flagged in the report, and no hold time
(a hold would hide the single sample at 7 counts and leave the drift
unresolved). His own figure for the load: over the fourteen still
postures of sitting 8, 12 counts of twist change the modeled elbow
gravity term by at most 0.36 mNm.

**What was built.**

- **The rule.** When a staircase's still window completes, the probe
  decides the upper-arm twist's limit for that staircase from its still
  position: 12 counts when that is within 10 degrees of zero, 6 counts
  otherwise. Each of the two staircases of a launch decides its own.
  Every other joint keeps 6 counts. A sample beyond the limit ends the
  staircase at once, as before.
- **The declared range, 10 degrees.** In every run so far the twist's
  still position was within 6 degrees of zero. The elbow's sensitivity
  to the twist grows with the sine of the twist angle: at 10 degrees,
  12.5 counts change its gravity term by at most about 5 mNm in the
  worst posture of the other joints (1.31 Nm times the sine of 10
  degrees times 12.5 counts, the two-link formula above), less than the
  9 mNm that the 6.5 counts already allowed on the shoulder tilt can.
  The 10 is a chosen figure, not a measured one.
- **The record.** The probe line of a new log ends with `twist_joint=2
  twist_counts=12 twist_range_rad=0.174533`. Each summary line ends with
  the staircase's `twist_limit_counts` and, when the wider limit applied
  and the twist went beyond the earlier one, the time and level of the
  first such sample (`old_limit_t`, `old_limit_level`). The console's
  closing block says which limit the twist had and when it passed the
  earlier one. A log without these keys is checked by the earlier rule.
- **Servo temperature.** A probe log now carries one line with the
  eight servos' temperatures before the run's first cycle and after its
  last (`# servo_temperature_c:`), read on the main thread from the
  feedback the session already has: nothing is taken inside a cycle.
- **The report tool** prints, per staircase: the width of the elbow's
  still band and the resulting distance of the threshold from the still
  position (2.5 or 3 counts); where a detection's sustained displacement
  began and what the confirming sample read; for how long the elbow had
  been within 2 counts before the staircase; every other joint's largest
  distance from its still position; the servo temperatures; and, for a
  staircase that went on past the earlier twist limit, the elbow's
  shift, the gravity term, the current error and the twist's distance
  before and from that sample on.

**What the owner decided for the elbow PD** (2026-12-02). The redesign
starts in simulation, with a plain PD and no integral term (it would
complicate the control logic). The objective: displaced by hand by 10
degrees in either direction and released at rest (20 degrees checked as
well), the elbow is at rest within 2 s, overshoots by at most 3 degrees,
stays below 1 rad/s, and holds cleanly hands off. How far short of its
reference it stops is an outcome to be reported, not a target: a plain
PD against a breakaway level of 0.4 to 0.9 Nm stops where its torque
falls below that level. If the plain PD falls well short, the trade-off
goes back to the owner.

**Verification of the trial's software.**

- Unit (`breakaway_probe_test` 32 cases, `breakaway_sequence_test` 12;
  7 new): 12 counts inside and 13 outside at five twist positions in
  the range; the 12.5-count tie allowed and a count more refused at
  every twist position in the range; 6 counts kept outside the range,
  with the boundary between 113 and 114 counts from zero; the first
  crossing of the earlier limit recorded once, with its level, and not
  at 6 counts nor on the 6.5-count tie; the shape of `rep6-np-08`'s
  lifting staircase (it now runs to its ceiling, and ends at the single
  sample under the earlier rule); and a launch whose two staircases get
  different limits. One earlier case, which asserted that 7 counts end
  the staircase on every other joint, now leaves the upper-arm twist to
  these cases.
- Emulator (`x7_pd_breakaway_smoke`): three new launched runs. The
  upper-arm twist creeps to 10 counts and the staircase goes on to the
  elbow's detection, with the crossing of the earlier limit in the log
  at its level; the twist goes to 14 counts and ends the staircase; the
  twist stands 11.4 degrees from zero and 7 counts end the staircase
  under the limit of 6. Twenty tampered copies of the new keys and of
  the temperature line are refused. A clean run stripped to the earlier
  format validates under the earlier rule, and the creeping run stripped
  the same way is refused. 22 launched runs and 92 refused copies in
  all.
- `check_float_log.py --pd` recomputes each staircase's limit and the
  crossing from the rows. The 82 kept hardware logs, sitting 8's
  included, get the same verdict text before and after the change (54
  valid, 28 refused).
- `tools/rate_limits.py` passes over the temperature line (it refused
  the new logs until then; the emulator test found it).
- The full suite passes: 750 of 750 (`ctest -j4`). A first run failed in
  the emulator test: while moving the temperature reading off the
  control thread, one line that attaches the probe to the log had been
  dropped. It was restored and the suite run again.

**Not covered.** A run on the arm with the wider limit, and the
temperature line from real servos. The tool's before-and-after block has
run on synthetic logs and on the emulator's log only.

### The elbow PD against dry friction: a first screen (2026-12-02)

An exploratory screen in simulation, for the redesign the owner asked
for. It asserts nothing and chooses nothing. The scenario: the elbow
under a plain PD (the present velocity estimate, `Kd` 0.25 Nm s/rad,
the top of what the ripple budget allows), every other joint floating
and held by its own dry friction; a hand moves the elbow 10 or 20
degrees from its reference, holds it until the arm is at rest and lets
go. Reply-paced 1 kHz loop, one cycle of dead time, the encoder in whole
counts, the simulator's viscous damping on the elbow at zero.

Varied: stiffness 1.5 to 25 Nm/rad, cap 0.5 to 1.5 Nm, the elbow's
breakaway level 0.4, 0.65 and 0.9 Nm (the spread of sittings 7 and 8
with a margin), sliding friction at 1.0, 0.75 and 0.5 times the
breakaway level (not measured on the arm), rotor inertia 0.005, 0.02
and 0.05 kg m^2, both directions: 54 runs per setting, 4266 runs in all
(hidden cases tagged `[elbow_pd_friction]` in
`joint_pd_elbow_sim_test`).

From 10 degrees, counting only the runs in which the elbow started:

| Stiffness [Nm/rad] | Cap [Nm] | Started | Rests within (either side) | Overshoot up to | Peak speed up to |
|---|---|---|---|---|---|
| 1.5 (the present top level) | 0.5 | 0 of 54 | | | |
| 3 | 0.5 | 18 of 54 | 7.0 deg | 0.0 deg | 0.61 rad/s |
| 5 | 0.5 | 18 of 54 | 3.1 deg | 1.4 deg | 1.00 rad/s |
| 5 | 0.8 | 36 of 54 | 6.5 deg | 1.9 deg | 1.09 rad/s |
| 8 | 0.8 | 36 of 54 | 2.9 deg | 3.4 deg | 1.53 rad/s |
| 8 | 1.0 | 54 of 54 | 5.3 deg | 3.8 deg | 1.61 rad/s |
| 12 | 1.0 | 54 of 54 | 2.9 deg | 4.4 deg | 1.99 rad/s |
| 17 | 1.0 | 54 of 54 | 2.7 deg | 4.8 deg | 2.22 rad/s |

What the screen says:

- **Whether the elbow starts is decided by the cap and by the stiffness
  times the displacement, against the breakaway level.** With the
  present cap of 0.5 Nm it starts only at the lowest of the three
  levels; a cap of 0.8 Nm leaves out the 0.9 Nm level; 1.0 Nm starts in
  every case, given at least about 5.2 Nm/rad at 10 degrees. This is
  what the elbow sitting of 2026-12-01 showed on the arm.
- **A setting that starts at every level is faster than the objective.**
  The owner's figures are 1 rad/s and 3 degrees of overshoot. With a
  1.0 Nm cap the worst cases reach 1.6 to 2.2 rad/s and 3.8 to 4.8
  degrees. The cap that breaks 0.9 Nm loose is 0.6 Nm more than a joint
  at the 0.4 Nm level needs, and that excess accelerates a joint of
  0.04 to 0.08 kg m^2 quickly. The speed is above 1 rad/s at the 0.4 Nm
  level even with sliding friction equal to the breakaway level (1.3
  rad/s at 8 Nm/rad).
- **More damping does not reach 1 rad/s.** At 12 Nm/rad and 1.0 Nm, a
  damping gain of 0.4 Nm s/rad (above the ripple budget) gives 1.8
  rad/s, and four times the allowed gain (1.0 Nm s/rad) still 1.26
  rad/s.
- **From 20 degrees it is worse for every setting that starts:** 2.2 to
  3.6 rad/s with caps of 0.8 and 1.0 Nm, and the motion stop (2 rad/s)
  would have ended 8 to 36 of the 54 runs. (The screen runs the stop as
  an observer only: it notes the first sample at which the stop would
  have fired and the simulation goes on, so the figures of such a run
  include motion a real run would not have had. Corrected 2026-12-03
  after the reviewer's reading; it said "ends".)
- **The other joints stay put** up to a cap of 1.0 Nm from 10 degrees;
  the shoulder tilt moves by up to 1.7 degrees in the harshest settings.

What it does not say. The simulated friction has two levels and nothing
else: no dependence on dwell or position, no presliding, no gear
flexibility. The sliding friction is an assumption; on the arm the
elbow crept slowly under a bias just above its breakaway level and
stood still again at once, which a joint that slides at half its
breakaway torque would not do. The trade-off between the working range
of a low cap and the speed of a high one goes to the owner; no setting
is chosen and no structure is added.

A practical finding: every simulated run leaves about 10 MiB of memory
unreleased, so a screen of this size must run one case per process
under a memory cap. Run without one, it exhausted the workstation's
memory on 2026-12-02. The leak is in the simulator's setup or the
library under it, not in the screen, and is not fixed.

**The aim, and the owner's choice** (2026-12-02). The owner states the
aim of this study: a reactive motion with 1 kHz current-mode control. It
is not a scientific research activity; a practical implementation is
more important. Measurements are worth making where they change that
implementation. After the screen he considers a fast return acceptable
and prefers the 1.0 Nm cap over a low cap with a limited working range
or a measurement of the sliding behaviour first. The first candidate
within it is 8 Nm/rad: from 10 degrees it stays under the motion stop's
2 rad/s in all 54 cases, resting up to 5.3 degrees short; from 20
degrees the motion stop would still fire in the easy-sliding cases. No
gain ladder is set and none of the ripple, flexible-mode, dead-time or
hold cases has run at these gains yet. The reviewer is asked what he
needs before a powered trial.

**The memory leak's cause** (2026-12-02). The dynamics library's
generated tree destroy frees only one child of the root. A heap keeps
everything under that child, but the k-d tree the mesh reader builds per
STL file hangs points on both, so half of it leaks at every model load:
29 MB over one small test under the leak detector, none with a
corrected destroy interposed. The fix is two lines in the library, which
is the owner's fork and pinned for every checkout; it is not applied
here.

**The leak fixed** (2026-12-02, the owner's decision). The two lines are
a commit on a branch of the owner's `zeda` fork, `fix/tree-destroy`,
with a test in the library that fails without them (a tree with nodes on
both children of the root: every node must be destroyed).
`tools/milib_versions.lock` on this branch pins `zeda` to that commit.
The geometry library, the only one that generates code from the changed
header, was rebuilt from clean and installed; in it only the tree's
functions changed, and the other installed libraries are byte for byte
as before. With it the leak detector reports nothing over the same small
test, and a 540-run case of the screen stays below 30 MiB instead of
about 6 GiB while printing the same lines as before the fix. The memory
cap is no longer needed for these cases; running them one per process
stays the practice, since each takes minutes.

Two things follow from where the commit lives. It is local until the
owner pushes it to his fork, so a fresh bootstrap of this branch (CI
included) cannot fetch the pinned commit before that. And the install
prefix is shared: every checkout on this workstation now runs on the
fixed library, whatever its own pin says.

**Side effects looked for** (2026-12-02, the owner's question). In the
whole library stack only the geometry library's k-d tree is generated
from the changed code. Its destroy is called in three places: the STL
reader, a normal estimation and a point-cloud matching; this repository
calls only the first, through the model load, and never touches the tree
itself. The heap generated from the same header keeps the root's second
child empty, so the new lines do nothing there. In all three callers
nothing reads a tree node after the destroy, and each tree is
initialised before use and destroyed at most once. Checked beyond reading:

- A copy of the geometry library built with a memory-error checker (not
  installed) ran all three callers over the arm's 24 mesh files, and the
  small simulation test: no use after free, no double free, no tree node
  left.
- Every mesh read three times in a row gives byte-identical vertices,
  faces and normals with the replaced and the new library, in the same
  time (0.42 s for the 72 reads), at a peak of 8.5 MB against 22 MB.

Not covered: the viewer tools, which read meshes through the same
reader, were not run; and the powered apps have run on the rebuilt
library only in the suite's emulator tests, not on the arm. The changed
function runs once per mesh at model load, before any control cycle.

The checker also reported something the fix did not cause and that was
there before it: for the first vertex of every file the reader searches
the still-empty tree, and that search reads one value in front of the
vertex. No effect on the meshes was seen. It is reported to the owner
and not changed.

### The stiffer candidates against the ladder's own checks (2026-12-02)

An exploratory repeat, in simulation, of the checks the present ladder
passed, at the two candidates of the 1.0 Nm cap: A, 8 Nm/rad, and B,
12 Nm/rad, both with the damping gain at 0.25 Nm s/rad. Hidden cases
tagged `[elbow_pd_candidate]` in `joint_pd_elbow_sim_test`; each prints
the regular case's criterion beside the present top level (1.5 Nm/rad,
cap 0.5 Nm), A and B, and asserts nothing about the outcome.

| Check | Present top level | A (8 Nm/rad) | B (12 Nm/rad) |
|---|---|---|---|
| Hold against 0.15 Nm and release, no friction: rests within two counts | yes | yes | yes |
| Damping ratio without friction (the ladder asks 0.33 or more) | 0.36 to 0.54 | 0.16 to 0.23 | 0.13 to 0.19 |
| Overshoot of the return over the deflection (under 0.45) | 0.04 to 0.26 | 0.36 to 0.61, met in 2 of 6 | 0.46 to 0.69, met in 0 of 6 |
| Time to rest after the release | up to 1.75 s | up to 0.96 s | up to 0.78 s |
| Encoder flicker, no friction: torque peak (under 0.20 Nm) | 0.190 Nm | 0.200 Nm | 0.199 Nm |
| Encoder flicker, no friction: torque standard deviation (under 0.068 Nm) | 0.063 Nm | 0.074 Nm | 0.079 Nm |
| Twice the gains with 5 ms more dead time: settles | yes | yes | yes |
| 13 Hz gear mode: decays | yes | yes | yes |
| 13 Hz gear mode: comes fully to rest | yes | a one-count toggle stays (0.108 Nm) in three of four cells | a one-count toggle stays (0.114 Nm) everywhere |
| 4.5 Hz mode planted at the elbow's inertia | grows, ended by the motion stop | the same | the same |
| Motion stop under a 2 Nm load: time to the stop, and how far | 0.11 s, 8.4 deg | 0.12 to 0.13 s, 9.8 deg | 0.13 s, 10.0 deg |
| Out and back, no friction: largest error | 0.7 to 2.3 deg | 0.2 to 0.6 deg | 0.2 to 0.4 deg |
| Out and back with 0.65 Nm of breakaway friction: rests | never moves | 2.3 to 3.6 deg short | 2.1 to 2.5 deg short |

What it says:

- **The candidates keep what protects the arm**: the motion stop acts
  as before, the 13 Hz mode still decays (the bound on the damping gain
  does not depend on the stiffness in this model class), and the loop
  settles with the dead time doubled several times over.
- **Without friction they ring.** The damping ratio is about half the
  ladder's lowest, and the return overshoots by up to 0.6 to 0.7 of the
  deflection, for up to a second. The deflection itself is five to
  eight times smaller than the present top level's, and on the arm the
  elbow has at least 0.4 Nm of friction; with friction on the simulated
  elbow nothing rings, because a 0.15 Nm load does not move it at all.
  The friction screen above is the test with motion.
- **The torque ripple from encoder flicker is 8 % (A) and 16 % (B) over
  the wrist's reference** when the simulated elbow has no friction, and
  under it when the elbow is stuck by its friction.
- **On the flexible model the reading keeps toggling by one count** and
  the PD answers it with about 0.11 Nm, where the ladder comes fully to
  rest.

A is the milder of the two on every count. Neither is set in
`tuning::elbow_pd`; that is a controller change for the reviewer.


### After the reviewer's reading of the candidates (2026-12-03)

The reviewer read the branch at `81f9fcd`. His position, in short:

- **Candidate A goes forward** to an elbow-only release trial from 10
  degrees, after a focused simulation and emulator check. He accepts the
  lower frictionless damping ratio as a documented trade-off if A meets
  revised criteria for the release with motion and for the hands-off
  hold.
- **The repeatability sitting is deferred,** with no commitment to run
  it later. At 10 degrees the present ladder's top level asks for
  0.26 Nm, below the lowest breakaway level seen; more staircases would
  not settle what decides A (whether it returns against an adverse load,
  and how fast it moves once it starts).
- **The twist-limit trial is accepted as built,** with one reporting
  defect (below).

**The defect: a crossing of the old limit that was not recorded.** A
twist that went from within the old limit to beyond the wider one in a
single sample ended the staircase correctly, but the probe returned
before recording that the old limit had been passed. The checker
repeated the ordering, and the report tool then said the twist had never
been more than 6.5 counts away. Confirmed with a unit case written
before the fix. What changed:

- **The probe** looks at the twist's old limit first on every staircase
  sample, before anything on that sample can end the staircase. The
  record no longer depends on what ends it or on the joint order. The
  stop, its reason, the joint named and the levels held are as before. A
  sample that is not a number ends the staircase and is no crossing.
- **The console and the checker's verdict** say which of three things
  happened after the crossing: the staircase went on; the same sample
  was beyond the wider limit and ended it; or it ended on that sample
  for another reason.
- **The checker** recomputes the same rule, so a log that records no
  crossing for such a jump (what the earlier binary wrote) is refused.
- **The report tool** states the crossing and that the same sample ended
  the staircase. Where a log records no crossing but its rows show the
  twist beyond 6.5 counts, it says that the record and the rows disagree
  in place of "never".
- **Tests:** seven unit sections (the jump from a whole-count and a
  half-count still position on either side, on the first sample, after
  an earlier crossing, with another joint ending the staircase on the
  crossing sample, another joint's jump with the twist at rest, a sample
  that is not a number, and the limit of 6); an
  emulator run in which the twist reads 0 counts on every row up to the
  end and 14 on the end row, with three refused copies; two report
  regressions and the guard. The 82 kept hardware logs get the same
  verdict from the checker before and after (54 valid, 28 refused); none
  of them was written with the twist's own limit.
- **Not covered:** the third wording (the staircase ending for another
  reason on the crossing sample) has unit cases only; the emulator
  cannot move two servos within one sample.

**His sensitivity runs, repeated.** Candidate A from 10 degrees, both
directions, the screen's lightest rotor inertia, with two of the
screen's assumptions varied: sliding friction down to a tenth of the
breakaway level, and a constant load of 0.12 Nm on the elbow from the
release on. These are sensitivities, not claims about the arm. His four
figures reproduce exactly; the full set of 24 runs:

| Breakaway | Sliding | Load | Peak speed | Overshoot | Rests |
|---|---|---|---|---|---|
| 0.4 Nm | 50 % | none | 1.61 rad/s | 2.6 deg | 2.6 deg past |
| 0.4 Nm | 50 % | 0.12 Nm aiding | 1.79 rad/s | 3.9 deg | 1.5 deg past |
| 0.4 Nm | 50 % | 0.12 Nm opposing | 1.44 rad/s | 1.3 deg | 1.3 deg past |
| 0.4 Nm | 10 % | none | 1.85 rad/s | 4.4 deg | 1.7 deg short |
| 0.4 Nm | 10 % | 0.12 Nm aiding | 2.02 rad/s | 5.6 deg | 1.0 deg short |
| 0.4 Nm | 10 % | 0.12 Nm opposing | 1.68 rad/s | 3.1 deg | 2.3 deg short |
| 0.9 Nm | 50 % | none | 1.24 rad/s | none | 0.1 deg short |
| 0.9 Nm | 50 % | 0.12 Nm aiding | 1.42 rad/s | 1.2 deg | 1.2 deg past |
| 0.9 Nm | 50 % | 0.12 Nm opposing | never moves | | 9.9 deg short |
| 0.9 Nm | 10 % | none | 1.78 rad/s | 3.8 deg | 3.8 deg past |
| 0.9 Nm | 10 % | 0.12 Nm aiding | 1.95 rad/s | 5.1 deg | 5.1 deg past |
| 0.9 Nm | 10 % | 0.12 Nm opposing | never moves | | 10.0 deg short |

The two directions agree within 0.01 on every figure. Every run that
moved was at rest within 0.41 s of the release, and the motion stop
would not have fired in any of them.

What it says:

- **A cannot start against 0.9 Nm of breakaway with 0.12 Nm more
  against it.** At 10 degrees A asks for 1.40 Nm and the cap passes
  1.0 Nm: 0.1 Nm of starting margin over the highest screened breakaway
  level. A run that never moves has a settling time of zero, so
  "started returning" has to be scored apart from "settled".
- **With easy sliding the return is faster and overshoots further** than
  the screen's worst (1.61 rad/s, 3.8 degrees): up to 2.02 rad/s and 5.6
  degrees with the load aiding.
- **A brief peak above 2 rad/s does not trip the motion stop:** it
  measures the displacement over at least 50 ms.

**A wording of the first screen corrected.** The screen runs the motion
stop as an observer and goes on; from 20 degrees the stop "would have
ended" 8 to 36 of the 54 runs, not "ends" them.

### Candidate A: the owner's criteria, the regression cases and the app (2026-12-03)

Candidate A is 8 Nm/rad and 0.25 Nm s/rad with the feedback torque
capped at 1.0 Nm. It has not run on the arm.

**The owner's acceptance figures** (decided 2026-12-03; the earlier ones
were 1 rad/s and 3 degrees, before he accepted a fast return):

| | Criterion |
|---|---|
| Release from 10 degrees, on the screen's friction | |
| Started | scored apart from "settled": a joint that never moves has not passed |
| At rest | within 2 s of the release |
| Peak speed | at most 2.0 rad/s, and the motion stop never fires |
| Overshoot | at most 5 degrees |
| Residual | recorded, no limit |
| Beyond the screen's friction (sliding at a tenth, 0.12 Nm of load) | only: the motion stop never fires; the rest is reported |
| Hands-off hold | |
| Encoder | within one count either side of the reference's count |
| PD's answer | within 0.12 Nm |
| Ripple | RMS of the PD's answer over the last 2 s at most 1.5 times the first 2 s |

**An accepted limit:** A does not start where breakaway friction plus an
opposing load reach the 1.0 Nm cap. Such a run is reported as "did not
start".

**The hold's encoder criterion was reworded once.** My first wording was
"two adjacent counts". It was tighter than the ladder's own
flexible-joint case, which allows motion within one count either side,
and tighter than the arm: in the level-1 hands-off hold of 2026-12-01
the encoder sat on two counts for 17.8 s except one sample on the third.
I had not checked the wording against that log before proposing it.

**Regression cases** (`joint_pd_elbow_sim_test.cpp`, tag `[elbow_pd_a]`,
regular; 52 runs in about 40 s):

| Case | Runs | Start | At rest | Peak speed | Overshoot | Motion stop |
|---|---|---|---|---|---|---|
| 10 degrees, the screen's corners | 16 | 16 | within 0.60 s | 1.61 rad/s | 3.75 deg | never |
| Beyond the screen (not asserted but the stop and the starts) | 20 | 16 | within 0.41 s | 2.02 rad/s | 5.6 deg | never |
| A load that breaks the elbow loose, then unloading | 8 | 8 | within 0.26 s | 0.60 rad/s | none | never |

- **The screen's corners** contain the full screen's worst run for every
  figure. Residuals: 2.6 degrees past to 5.3 degrees short.
- **Beyond the screen,** the four runs with 0.9 Nm of breakaway and
  0.12 Nm opposing do not start, with the PD at its cap on every update;
  that is asserted as the accepted limit.
- **The load** is the sliding friction plus what 8 Nm/rad answers at
  half the cap's deflection (0.9 and 0.825 Nm). Under it the elbow comes
  to rest 5.0 to 5.7 degrees away with the PD inside its cap. The
  ladder's 0.15 Nm load never moves a joint with dry friction.
- **The motion stop at A:** 2 Nm on the held elbow ends the run on speed
  after 0.12 to 0.13 s, and 1 Nm on the floating forearm twist after
  0.13 s, both within the ladder's bounds.

**The hands-off hold** (6 s windows):

| Situation | From the reference | Largest answer | RMS first / last 2 s |
|---|---|---|---|
| Rigid joint, dry friction 0.4 Nm | 0 counts | 0 | 0 / 0 |
| Rigid joint, no friction, coin-toss flicker | 1 count | **0.200 Nm (not met)** | 73.6 / 72.9 mNm |
| 13 Hz flexible joint, rotor 0.005 | 1 count | 0.109 Nm | 37.3 / 37.5 mNm |
| 13 Hz flexible joint, rotor 0.02 | 1 count | 0.108 Nm | 10.5 / 11.8 mNm |
| 13 Hz flexible joint, rotor 0.05 | 1 count | 0.108 Nm | 7.4 / 7.4 mNm |

- **The one miss: 0.200 Nm with coin-toss flicker.** The model lets a
  reading jump two counts in one sample, and the damping gain answers
  each count with about 0.1 Nm. It depends on the damping gain alone;
  the ladder's top level has the same. The owner keeps the 0.12 Nm
  figure and records this as a miss in a model harsher than the arm. It
  is printed by the case and not asserted.
- **What the arm's encoder did.** In the level-1 hold of 2026-12-01
  (17,762 samples) every step was one count. A's gains answering those
  recorded readings give at most 0.109 Nm. That is an open-loop figure
  (the answer's effect on the joint is not in it), and it leaves little
  room under 0.12 Nm.
- **On the flexible joint the encoder's counts keep a small cycle
  alive:** the reference's count and both neighbours. A hidden case
  compares the ladder (`[.][elbow_pd_a_hold]`):
    - The steady 13 Hz cycle on the lightest rotor goes with the damping
      gain. The ladder's top level shows it too (306 changes in 6 s,
      against A's 301), and A's stiffness with 0.20 or 0.15 Nm s/rad
      does not sustain it.
    - Sparse single-count excursions go with the stiffness. They appear
      on every rotor at 8 Nm/rad and hardly at all on the ladder.
- **Not modelled:** the flexible-joint fixture has no friction, so what
  the elbow's friction does to that cycle is not shown here. The powered
  hold answers it.

**The app.** `x7_pd --joint elbow --loop reply --level A` selects A by
name, outside the three-level ladder:

- **Refused before any bus contact:** on the wrist, with `--move`, with
  any other spelling.
- **The cap is the run's.** The log's `# pd:` line says `level=A kp=8
  kd=0.25 cap_nm=1`; the instructions before the switch state the gains
  and the cap and say that the return is fast and can reach the motion
  stop.
- **The checker** accepts `level=A` on the elbow only, with exactly these
  values and as a hold, and recomputes the PD's law with A's cap.
- **Unchanged:** the ladder's levels, the motion stop, the release
  protocol, the backstops, the shutdown.

**Emulator test** (`pd_smoke.sh`, reply mode, three launched runs at A):

| What | Shown by |
|---|---|
| Selection | the log line, the console's instructions and summary, the checker's verdict; a ladder run beside it still says 0.5 Nm |
| Deferred engagement | no feedback and the reference following the joint until the release; the elbow carried 0.18 rad (and 0.13 rad) before it without effect |
| Gain ramp | the feedback equal to the elapsed fraction of 0.5 s times the law on every row |
| The 1.0 Nm cap | exactly +1.0 Nm and exactly -1.0 Nm on more than 3,400 rows each in both runs, flagged, with errors up to 0.33 rad |
| Headroom, gravity positive | gravity term 1.16 to 1.33 Nm; totals 0.16 to 2.33 Nm sent unchanged |
| Headroom, gravity negative | gravity term -1.10 to -1.32 Nm; totals -0.10 to -2.32 Nm sent unchanged |
| Largest current | 393 counts (1.06 A) against the limiter's 648 counts (1.74 A); the limiter acted on no row |
| Motion stop | the elbow moved at 4 rad/s after the release: stopped on speed at 2.06 rad/s, verified shutdown, exit status 1 |
| Normal end | the operator's second ENTER, verified shutdown, exit status 0 |
| Refused logs | seven altered copies (another cap, other gains, the wrist, a reference motion, an unknown level, a ladder log relabelled) |

The emulator's servos do not model the arm's dynamics: these runs show
what the program computes and sends, not how the elbow answers.

Full suite: 756 of 756.

### The reviewer's reading of candidate A's checks (2026-12-03)

The reviewer read `616f9f3`, reran the five candidate A cases, the probe
and sequence unit cases and the report regressions, and replayed the
saved emulator logs. His position:

- **The crossing fix is confirmed** and closes his finding.
- **A meets the simulation and emulator checks he asked for,** with the
  one known hold miss (0.200 Nm with coin-toss flicker). He found no
  controller change that has to come first.
- **The reworded encoder criterion is a loosening,** not a correction: a
  trace on the reference's count and both neighbours passes it and fails
  "two adjacent counts". He holds it a reasonable, documented choice for
  this trial, since the torque and ripple criteria judge the
  controller's answer separately.
- **The 0.12 Nm figure stays on the arm.** The 0.109 Nm from the arm's
  earlier readings supports trying the hold; only the closed-loop hold
  at A can show whether it passes. Scoring the commanded answer and
  reporting the measured current beside it is appropriate.
- **Next is a hands-off hold, in a run of its own,** scored before
  anyone pushes the elbow: a fixed 6 s window after the gain ramp, the
  three figures applied as written, and the session ended at the hold if
  any of them misses. A single two-count step can pass 0.12 Nm without
  visible movement.
- **Before a hand-displaced release, two things have to be settled:**
    - The let-go must be observable. The first ENTER anchors the PD
      before the hand moves the elbow, and the log cannot tell when the
      hand let go, least of all when the elbow never starts.
    - The 10 degree limit must be usable before the let-go (a visible
      angle reference or a live readout), and the speed estimate and its
      window stated beforehand. The simulation uses the true joint
      speed; the motion stop a 50 ms average.
- **Scoring rules for that release:** figures whose let-go time or angle
  is uncertain count as indeterminate. The first trial's limits apply to
  the run as observed: the arm's sliding friction is unknown, so a miss
  cannot be assigned afterwards to an off-screen simulation case.

`tools/pd_hold.py` scores a hold log by these rules.

### Candidate A's return as a reference step (2026-12-03)

The reviewer's two conditions for a hand-displaced release (an
observable let-go, a usable 10 degree limit) were put to the owner as
three options: a reference step in software, a hand release with a key
mark and a live angle readout, or a hand release with a synchronized
video. **The owner chose the step:** no hand is part of the measurement,
and the time and the angle are exact in the log. It is a controller
change and goes to the reviewer before any use on the arm.

**What it is.** `x7_pd --joint elbow --loop reply --level A --step
positive|negative`:

- **The step:** 8 s after the release marker the elbow's reference moves
  by 10 degrees in the named direction, all at once, and stays
  (`JointPd::startStep`). Positive straightens the elbow, negative bends
  it further. Nothing is blended: the feedback sees the whole
  displacement in one update and answers with its cap, as it would for a
  joint let go at rest that far from its reference.
- **Why 8 s:** the hands-off hold's scored window ends 7 s after the
  marker, so every step run carries a scored hold before its step.
- **Why 10 degrees:** it is the displacement of the owner's figures. At
  it A asks for 1.4 Nm and the cap passes 1.0 Nm.
- **Room:** the step needs 20 degrees to the elbow's soft limit on its
  side (the step and 10 degrees more; the return overshot by up to 5.7
  degrees in simulation). Without that room it is refused at the marker
  and the run is a plain hold. The direction is never swapped.
- **Offered only so:** on the elbow, with candidate A, without `--move`
  and without the probe. Each other use is refused before any bus
  contact.
- **If the elbow does not start,** the PD pushes with 1.0 Nm until the
  run ends, and the forearm may swing when it is touched. The console's
  instructions say so before the switch.
- **Unchanged:** the motion stop (its reference posture is the release
  posture; 10 degrees is inside its 30), the cap, the gain ramp, the
  backstops, the second ENTER and the shutdown.

**A step is not the same experiment as a release.** With a hand, the PD
already pushes at its cap before the let-go; with the step, the torque
goes from zero to the cap in one update. The owner's figures for the
release are applied to the step unchanged, with "the release" read as
"the step". The two are compared below.

**The speed estimate, stated beforehand.** The 2.0 rad/s figure is
scored on the encoder's displacement over a 10 ms window: for each row,
the first later row at least 10 ms on, and the difference of the two
readings over the time between them.

| Estimate | Against the true peak speed, 16 simulated corners |
|---|---|
| 10 ms window (the criterion) | 0.01 to 0.14 rad/s above |
| 20 ms window | 0.01 below to 0.06 above |
| 50 ms window (the motion stop's) | 0.05 below to 0.01 above |

- **Why 10 ms:** on these 16 corners it never read below the true
  peak, and it moves in steps of one count per 10 ms (0.15 rad/s), so it
  errs on the strict side by up to one step. Beyond the corners it does
  read below (the next section).
- **On the arm's earlier logs** it read well above the servo's own
  velocity at brief peaks (2.45 against 1.89 rad/s, 1.99 against 1.44,
  1.53 against 1.18). The 20 ms and 50 ms estimates, the servo's reading
  and the host's estimate are printed beside it, with no figure on them.

**Simulation** (`joint_pd_elbow_sim_test.cpp`, tag `[elbow_pd_a_step]`,
regular; the friction harness with a step in place of the hand):

| Case | Runs | Start | At rest | Peak speed | Overshoot | Motion stop |
|---|---|---|---|---|---|---|
| Step on the screen's corners, both signs | 16 | 16 | within 0.60 s | 1.63 rad/s | 3.77 deg | never |
| Beyond the screen (only the stop and the starts asserted) | 20 | 16 | within 0.41 s | 2.03 rad/s | 5.7 deg | never |

- **Residuals on the corners:** 2.7 degrees past to 5.3 degrees short.
- **The full 54-run grid** (hidden, run once) has every worst figure on
  a corner.
- **The four runs that do not start** are the release's four: 0.9 Nm of
  breakaway with 0.12 Nm opposing.
- **The motion stop has almost no room beyond the screen.** With 0.4 Nm
  of breakaway, sliding friction at a tenth of it and the load aiding,
  the stop's own 50 ms average reached 1.994 rad/s against its limit of
  2.0. A swing only slightly faster than that would end the run by the
  motion stop, which is a miss on the speed criterion.
- **The wait before the step is 2 s in these cases,** not the app's 8 s,
  to keep the suite short. Every run is checked to rest on its
  reference's count with the ramp complete at the step. The 16 corners
  rerun once at 8 s differed by at most 0.001 rad/s, 0.02 degrees and
  0.01 s.

**The step beside the release** (the same 16 corners; step minus
release):

| Figure | Difference |
|---|---|
| Peak speed | 0.00 to +0.02 rad/s |
| Overshoot | -0.01 to +0.06 deg |
| Settling time | 0.00 to +0.18 s |
| Residual | -0.07 to +1.79 deg |
| Started | the same in every corner |

The two largest differences come from one corner (0.4 Nm, sliding at
half, the lightest rotor, the negative direction): after overshooting by
2.6 degrees the elbow slips back once, where the released one stays.

**On the 13 Hz flexible joint** (no friction in this fixture, so the
owner's figures are not applied to it; both directions agree):

| Rotor | Peak link speed | Gear deflection | Overshoot | Within 2 counts after |
|---|---|---|---|---|
| 0.005 | 1.99 rad/s | 56 mrad | 4.8 deg | 1.1 s |
| 0.02 | 1.82 rad/s | 14 mrad | 5.4 deg | 1.6 s |
| 0.05 | 1.47 rad/s | 5.6 mrad | 6.1 deg | 2.6 s |

- The oscillation decays in every run (asserted), the PD leaves its cap
  after 42 to 65 updates, and the motion stop does not fire (its largest
  average 1.87 rad/s).
- Applied to this frictionless joint, the owner's figures would be
  missed on the two heavier rotors (overshoot, and the settling time on
  the heaviest). The arm's elbow has friction; how much of this it
  removes is not shown.

**Emulator** (`pd_smoke.sh`, reply mode, four launched runs):

| Run | Shown by the rows and the console |
|---|---|
| Positive step, the emulated elbow then moved to the new reference | the reference at the anchor up to the step and 10 degrees on from the first row after marker + 8 s; +1.0 Nm, flagged, from that row until the error is within the cap's reach; the limiter never acting; a normal end |
| Negative step, the elbow never moved | -1.0 Nm, flagged, on every row from the step to the end; a normal end |
| Refused step (the elbow 8 degrees from its limit) | the refusal line, the reference at the anchor on every row |
| Step ended by the motion stop | the step's line, then the stop at 2.06 rad/s, the verified shutdown, exit status 1 |

- **Refusals before any bus contact:** with a ladder level or none, on
  the wrist, with `--move`, with the probe, another word, twice.
- **The checker** recomputes the step (its row, its size and sign, the
  law with A's cap) and refuses eleven altered copies: other gains,
  another size or delay, the step a row early or late, a row put back,
  a drift, the sign flipped, a step log declared a hold, a refused step
  that steps anyway.
- The emulator's servos do not model the arm's dynamics: the "swing"
  is a programmed ramp that stands in for it.

**Tools.**

- **`tools/pd_step.py`** scores a step log over the 4 s after the step:
  PASS, MISS (a joint that never starts is a miss, reported as "did not
  start"), or INDETERMINATE (the run ended early, the step was refused,
  rows are missing, the elbow was not at rest before the step).
- **`tools/pd_hold.py`** scores the hold before the step of the same
  log.
- **`tools/pd_phases.py`** shows the step as a phase of its own.
- All three run on the emulator's step logs in the smoke test.

**Not covered:** the step has not run on the arm; friction on the
flexible joint; a friction that falls with speed.


### The reviewer's reading of the reference step, and the step's rest check (2026-12-03)

The reviewer read the step at `2437b4a` and reproduced the simulation
figures, the paired comparison with the release, the hold scoring on the
arm's two earlier logs, the four emulator logs and the eleven altered
copies. His reading:

- **The hands-off hold at A is ready for the owner's decision,** in a
  run of its own. A passed scoring window and the decision to go on are
  kept apart (a motion stop can come after the window), and a motion
  stop is never a reason to repeat a run.
- **The step may stand in for the hand release,** for the owner's aim.
  The result on the arm is to be called a **reference-step response**:
  recovery from an external push is a separate capability, because the
  step was compared with a release on the rigid model only. The owner's
  limits stay on the arm's run; the flexible joint's 6.1 degrees and
  2.6 s are the reason.
- **The speed figure is the "peak 10 ms encoder speed",** accepted as
  the declared metric once its endpoints are fixed (below).
- **Three corrections before the first powered step,** all made here.
  After them and a successful hold: one direction, the log reviewed,
  then the other.

**1. The step is taken only from rest on the anchor.** The app checked
the room at the engagement, scheduled the step 8 s ahead and applied it
on time, wherever the elbow then was. The simulation started every step
from rest on the anchor's count; nothing made the arm's run do so, and
the scorer passed a synthetic trace resting 57 counts (5 degrees) off
its anchor, a step of 15 degrees in effect.

- **The controller decides** (`JointPd::startStep`, now with a rest band
  and a rest time): in the first update after the step's time, the step
  is taken only when every reading of the 0.5 s up to and including that
  update lay within one encoder count of the anchor's. Otherwise it is
  dropped for good: the reference stays at the anchor and the run goes
  on as a hold. The band is the hold criterion's own.
- **"Still" is this band and nothing else.** No speed is tested. An
  elbow that starts to creep just before the step and is still within
  one count when its time comes is stepped.
- **The record:** one console line in the deciding cycle (`elbow
  reference step NOT taken at t=... s: ... (57 counts away at the step's
  time); it is held there, with no step`), and in `# pd_summary:`
  `move_started=0 move_refused=2`. `move_refused=1` remains the step
  refused at the release for want of room; `move_started=1` now means
  the step was taken.
- **The checker** recomputes the check from the rows and refuses a step
  taken with a reading outside the band, a step dropped although every
  reading was inside, and the summary's contradictions (five altered
  copies).
- **The scorer** applies the same condition to the rows of a taken step
  and applies its gap rule over the whole 0.5 s before the step (it
  looked at 0.1 s). A dropped step earns nothing; its output names how
  far off the anchor the elbow was.

| Where | Situation | Outcome |
|---|---|---|
| Unit | readings on the band's edge, one count off; an excursion ending the update before the window | taken |
| Unit | one reading outside the band inside the window, or exactly at its start; two counts off throughout; a window that reaches before the watch began | not taken, no jump in the feedback, the anchor for good |
| Simulation, friction | at rest 57 counts off its anchor (the PD answering 0.70 Nm against 0.9 Nm of breakaway), both signs | not taken; the elbow does not move, the answer does not jump |
| Simulation, friction | dragged through the band at the step's time (on the anchor's count, 0.023 rad/s) | not taken |
| Simulation, friction | an excursion of 20 counts, back on the anchor's count 0.70 s before | taken; the owner's figures met (1.62 rad/s, 2.64 deg, 0.20 s) |
| Simulation, friction | the same excursion, back 0.30 s before | not taken |
| Emulator | the elbow moved 57 counts 6 s before the step's time and left there | not taken; -0.6995 Nm before and after the deciding row; a normal end |
| Emulator | the elbow leaving its anchor's count 0.28 s before the step's time | not taken (7 counts away) |
| Emulator | 5 counts off, back 1.46 s before | taken, then as the first step run |

The existing step cases are unchanged by the check: all 52 step lines,
16 release lines and 6 flexible-joint lines print the same figures as
before, every step taken.

**2. Both ends of every speed pair lie inside the 4 s.** The scorer
restricted the first reading of each pair to the scoring window and
searched to the end of the log for the second. With every row inside the
window held fixed and motion added right after it, the reviewer's peak
went from 0.92 to 3.07 rad/s and the verdict from PASS to MISS. Both
readings must now lie in the window, for the 10, 20 and 50 ms figures.
A test compares four logs that differ only outside the window (before
the 0.5 s, after the 4 s, both): text, figures and exit status must be
equal. No other measure read a row outside. The simulation's own
estimate got the same rule; none of its figures changed.

**3. A recorded motion stop keeps its miss.** A step ended by the motion
stop with a row gap was INDETERMINATE with the speed criterion "not
scored". Now a stop recorded at or before the window's end on a taken
step is always a miss on the speed criterion and the verdict is MISS;
the criteria that lack evidence (a gap, the run's end, the starting
condition) are "not scored", each with its reason.

**The peak 10 ms encoder speed against the true peak, in simulation:**

| Runs | Estimate minus true peak | Largest estimate |
|---|---|---|
| The 16 corners | +0.013 to +0.136 rad/s | 1.69 rad/s |
| The full 54-run grid | -0.013 to +0.138 rad/s | 1.69 rad/s |
| Beyond the screen (16 runs that start) | -0.016 to +0.130 rad/s | 2.15 rad/s |

- It estimates the peak and does not bound it: off the corners it also
  reads below the true peak, in the grid and beyond the screen.
- **The 2.0 rad/s limit is now asserted on this estimate** for the 16
  corners and the hidden grid, beside the true peak: it is what the arm
  is scored with.
- **Beyond the screen the estimate passes 2.0 rad/s** (2.15, with 0.4 Nm
  of breakaway, sliding at a tenth, the load aiding; true peak 2.03).
  The owner's figures do not apply to those runs in simulation. On the
  arm such a reading is a miss on speed: the arm's sliding friction is
  not known, and the reviewer has said a miss is not excused afterwards
  by an off-screen case.

**The two verdicts of one log are separate.** In the emulator run whose
elbow was moved off and came back, the step passes `pd_step.py` and the
hold before it misses `pd_hold.py` (5 counts inside the hold's window).

**The emulator test and this host's timing.** The tools call a log with
more than 2 ms between two rows of their window INDETERMINATE. The
emulated loop runs on a host that is not a real-time one, and in one
full-suite run a hold's window had a 5.2 ms interval: `pd_hold.py`
answered INDETERMINATE, rightly, and the test, which expected PASS,
failed. The test now says so and does not assert a tool's verdict on
such a log, when missing rows are the tool's only reason; any other
answer fails as before. The tools' own rules are unchanged, and their
regressions run on synthetic logs.

**Not covered:** neither the hold nor the step has run on the arm; the
rest check tests no speed; friction on the flexible joint; a friction
that falls with speed.

### On the arm (2026-12-03, sitting 9): the hands-off hold at candidate A

One powered run, on the program the reviewer verified (`2437b4a`): the
elbow held by candidate A with nobody touching the arm for 21 s. The
operator saw and heard nothing unusual.

| Figure (the 6 s from 1 s after the engagement) | Measured | Criterion |
|---|---|---|
| Encoder, from the reference's count | 1 count | at most 1 count |
| Largest PD answer | 0.108 Nm | at most 0.12 Nm |
| RMS of the answer, last 2 s against first 2 s | 0.0564 against 0.0566 Nm (ratio 1.00) | at most 1.5 |

- **The window passes** (`tools/pd_hold.py`, the reviewed version and
  the present one print the same). The log is valid (`check_float_log.py
  --pd`): the cap acted on no row, the limiter on none, the motion stop
  was armed and did not trip.
- **The whole run, not only the window:** every arm joint stayed within
  one count of its place from the release to the end (21.07 s); the
  largest answer over the run was 0.108 Nm.
- **The encoder flickers between two adjacent counts,** about 480 times
  a second (40 % of the readings on the upper count), and the damping
  gain answers each flicker: an RMS of 0.056 Nm in the PD's answer and
  0.043 Nm in the measured torque, on a gravity load of 0.85 Nm. The
  flicker is broadband (two thirds of the answer's power above 200 Hz,
  3 % below 50 Hz), as in the level-1 hold of 2026-12-01, where it came
  84 to 167 times a second with an RMS of 0.013 to 0.018 Nm. It does
  not grow: the RMS over three successive 6 s spans is 0.0562, 0.0564,
  0.0563 Nm. No 13 Hz cycle of the kind the flexible-joint simulation
  showed is visible.
- **The room under 0.12 Nm is as small as predicted** (0.109 Nm from the
  level-1 readings, open loop). No reading stepped two counts in the
  run; one such step would miss the figure.
- **Loop:** 24,281 cycles at a mean of 1000.00 Hz, one feedback interval
  over 1.5 ms, no read or write failure. That interval, 1.584 ms, ended
  at run time 4.9618 s, inside the scored window (corrected after the
  reviewer's reading: this record first placed it outside). It is below
  the tools' 2 ms rule, so the window stands. The tools measured row
  intervals on the `t` column, which is rounded to 0.1 ms and showed
  1.5 ms. The timing probe before it: 60,003 cycles, no failure.

Whether the flicker's higher rate at A comes from the gains or from
where the elbow happened to sit between two counts is not shown by one
run.

### Before the first powered step: how a step run ends (2026-12-03)

The reviewer verified the three corrections at `5372174` and reproduced
sitting 9's figures. His reading, and what followed from it:

- **The rest check stands for the first step,** as a position rule with
  no speed threshold: every observed elbow reading within one count of
  the anchor for 0.5 s. A reversal inside the band can be faster at an
  instant than the band's width over 0.5 s suggests.
- **Both verdicts are kept, and a run on the arm counts only when both
  pass:** the hold window before the step and the step.
- **One issue before power: the end of a run with the elbow still
  pushed.** The run sheet had the operator take hold of the forearm
  before the second ENTER. After a step the elbow could not follow, the
  PD pushes with 1.0 Nm to the end of the run. After a step that was not
  taken, the old reference stays, and an elbow off its anchor is still
  pushed back (0.70 Nm in the emulator's 57-count case); the sheet's "no
  stored push" for that case was wrong. In both, a hand on the forearm
  can break the friction loose while the controller pulls.
- **The owner's decision:** a step run is ended with the arm untouched.
  The second ENTER is pressed without taking hold, the whole arm goes
  limp at once, and he catches it then. The reviewer had suggested a
  passive support checked in the chosen posture; the owner catches the
  arm himself and holds to his decision that such checks are his.
- **The console agrees with the sheet.** For a step run the instructions
  say `To end the run, do NOT take hold of the arm first`, with the
  reason, and the marker's line says `press ENTER again WITHOUT touching
  the arm (it goes limp at once: catch it then)`. A hold keeps its own
  wording. The program's behaviour at the second ENTER is unchanged; the
  emulator test asserts the wording of both kinds of run.
- **The owner's second decision:** both directions are run in one
  sitting, the servo power left on, the second after a successful first.
  The reviewer's scope was a review of the first log before the other
  direction; the owner decided that going on is his and the developer's
  call, without the reviewer's confirmation. The check between the two
  runs is the two scoring tools' verdicts and what the operator saw and
  heard. After a motion stop his rule of 2026-12-02 applies: a relaunch
  when the cause is known.
- **Row intervals are measured on the high-resolution stamps.** The
  reviewer found that sitting 9's 1.584 ms interval lay inside the scored
  window, where the tools showed 1.5 ms from the `t` column (0.1 ms
  resolution). `pd_hold.py` and `pd_step.py` now take the length of each
  interval from the `feedback_time` stamps (1 us) where a log has them;
  which rows belong to a window is still decided on `t`. A stamp that is
  missing, not a number or not after the previous one inside the scored
  span makes the run INDETERMINATE. Sitting 9's hold scores the same,
  with its largest interval now printed as 1.584 ms.
- **The emulator test's timing exception is narrowed,** as the reviewer
  asked: on the step ended by the motion stop, `pd_step.py`'s miss on
  the speed criterion is asserted whatever the host did, since that
  verdict is the regression the third correction is about.

### On the arm (2026-12-04, sitting 10): the 10 degree reference step at candidate A

Two powered runs on the program built at `4f116bd`, one step in each
direction, the servo power left on between them. Both steps were taken
(the rest check passed), both were answered by one swing without
oscillation, and the motion stop never fired. The hold before the
positive step missed the ripple figure; the hold before the negative
step passed.

| Figure | Positive (elbow straightens) | Negative (elbow bends) | Criterion |
|---|---|---|---|
| Hold: encoder from the reference's count | 1 count | 1 count | at most 1 count |
| Hold: largest PD answer | 0.109 Nm | 0.109 Nm | at most 0.12 Nm |
| Hold: RMS last 2 s against first 2 s | 0.0102 against 0.0068 Nm (ratio 1.504) | 0.0380 against 0.0409 Nm (ratio 0.93) | at most 1.5 |
| Hold verdict | MISS | PASS | |
| Step: started | 130 counts within 0.5 s | 113 counts within 0.5 s | more than 2 counts |
| Step: at rest | after 0.23 s | after 0.17 s | within 2 s |
| Step: peak 10 ms encoder speed | 1.53 rad/s | 1.53 rad/s | at most 2.0 rad/s |
| Step: overshoot | 1.43 deg | none | at most 5 deg |
| Step: residual | 1.34 deg past | 0.16 deg short | recorded |
| Step verdict | PASS | PASS | |

- **By the rule that a run counts only when both verdicts pass,** the
  negative run counts and the positive run does not. No figure was
  changed after the runs.
- **Both logs are valid** (`check_float_log.py --pd`). The cap acted on
  50 rows after the positive step and 40 after the negative one (the
  last 0.050 s and 0.043 s after the step); the limiter acted on no
  row. The motion stop's own 50 ms average peaked at
  1.29 and 1.35 rad/s against its 2.0.
- **The swing:** in the positive run the elbow reached 130 counts
  (11.43 degrees) after 0.25 s and stayed on 129 to 130 counts for the
  remaining 8.6 s, 1.34 degrees past the reference with the PD pulling
  back at 0.19 Nm against the friction. In the negative run it reached
  113 counts after 0.19 s and stayed on 111 to 112 counts for 12.6 s,
  under the reference by less than two counts.
- **Against the simulation's 16 corners:** every figure lies inside
  their range (peak 10 ms encoder speed up to 1.69 rad/s, overshoot up
  to 3.8 degrees, at rest within 0.60 s, residual from 2.7 degrees past
  to 5.3 degrees short).
- **The other joints:** the shoulder joint 1 was kicked by 1.23 degrees
  (positive) and 0.79 degrees (negative) and ended 0.62 and 0.44 degrees
  from where it was; joint 0 moved 0.35 and 0.18 degrees; no other joint
  moved more than 0.26 degrees.
- **The missed ripple figure is the case named beforehand:** a hold that
  is nearly silent in its first 2 s. In the positive run the elbow sat on
  the reference's count and read the next count for single samples, more
  often as the hold went on: 2 reading changes in the first second after
  the engagement, 22 in the last second before the step, and the RMS of
  the answer rose with them from 0.002 to 0.012 Nm. The readings never
  left those two counts, the single samples came at irregular gaps (3 ms
  to 0.95 s), and after the step the rate stayed at 20 to 32 changes a
  second for 8 s, with an RMS about the mean of 0.011 to 0.014 Nm over
  each second (0.0126 Nm from 1 s after the step to the end). That figure is
  the variation about the steady answer of -0.187 Nm with which the PD
  pulls the elbow back toward its reference; it is not the ripple
  figure's RMS, which is of the whole answer and would read 0.187 Nm
  there (labelled after the reviewer's reading). Before the step the
  mean answer is zero and the two are the same. The ripple that missed
  is a fifth of sitting 9's, which passed.
- **The same gains gave very different flicker rates.** Three holds at
  candidate A: 2 to 22 reading changes a second (this positive run),
  181 to 308 (this negative run, RMS about the mean 0.035 to 0.043 Nm,
  steady before and after the step), about 480 (sitting 9, 0.056 Nm).
  So the gains alone do not set the rate. An elbow resting near the
  transition between two counts is a plausible explanation, and no more
  than that: these runs do not show where within a count the elbow sat,
  nor that the place alone made the difference (corrected after the
  reviewer's reading: this record first said that the place alone moves
  the rate by a factor of fifty).
- **Loop:** 22,198 and 26,142 cycles at a mean of 1000.03 Hz, no feedback
  interval over 1.5 ms (largest 1.180 and 1.157 ms on the
  `feedback_time` stamps), no read or write failure.
- **The timing probe is of the day before** (2026-12-03, in the same
  shell: 60,002 cycles, no read or write failure, one period of
  1.528 ms). The sitting's directory carries that date.
- **The end of each run:** the operator's second ENTER, 8.7 and 12.7 s
  after the step; the verified shutdown completed in both.

The operator saw and heard nothing unusual in either run, and caught the
arm safely at the end of each, as he had expected. He reads the ripple
figure as possibly too strict for a hold this quiet. The figure stands
as written until he decides otherwise.

### The reviewer's reading of sitting 10 (2026-12-04)

The reviewer reran the checker and both scoring tools on the two logs
and matched the four files against the archive manifest. His reading:

- **Both 10 degree reference steps passed.** The negative run passed the
  hold and the step; the positive run missed only the hold's ripple
  figure, so only the negative run counts under the both-verdicts rule.
  One swing each, with no sustained oscillation visible at the encoder's
  resolution: a reactive reference-step response of the elbow in the two
  tested postures. One run per direction leaves repeatability open.
- **The ripple miss is real, and weak evidence of an instability.** In
  the window's first 2 s, 7 of 2,000 readings were on the neighbouring
  count; in its last 2 s, 16 of 2,000. That moved the RMS of the answer
  from 0.006749 to 0.010152 Nm, 0.000028 Nm above the allowed value. The
  elbow stayed on the same two adjacent counts and the largest answer
  stayed at 0.1086 Nm. At so low a baseline a few more one-count
  excursions decide the ratio.
- **The recorded miss is kept.** If the figure is revised for future
  sittings, he asks for an absolute ripple allowance for quiet holds,
  defined beforehand, with the encoder and the largest-answer figures
  retained. These two runs alone do not establish its value. Whether to
  revise it is the owner's decision.
- **Two interpretations corrected** in the section above: the flicker's
  rate (a plausible explanation, not a shown cause), and the post-step
  ripple (an RMS about the mean, not the ripple figure's RMS).
- **The three commits:** no objection to the row intervals on the
  `feedback_time` stamps or to the emulator test's strict check on the
  stopped step. On the console's wording for the end of a step run he
  agrees with removing the instruction to grip a forearm that may be
  loaded, and objects to `goes limp at once; catch it then`: the second
  ENTER requests the end of the run, and the program confirms torque-off
  only after the shutdown sequence has succeeded. Neither run tested a
  shutdown with the elbow stuck at its 1.0 Nm cap.
- **The wording now says so.** The instructions read `this asks the
  program to end the run and switch the torque off, and the whole arm
  goes limp when it does, normally within a moment, so stay ready for
  it. Only RUN OVER confirms that the torque is off`, with a reported
  shutdown fault named as the case in which the arm is treated as
  powered; the
  marker's line read `it asks for the shutdown; the torque is off only
  once RUN OVER is printed` (reworded again after his second reading,
  below). The console no longer tells the operator to
  catch the arm: catching it as it goes limp is the owner's own
  procedure, by his decision of 2026-12-03. The program's behaviour is
  unchanged, and the emulator test asserts the new lines and refuses
  the old ones.

### The ripple figure becomes a recorded value (2026-12-04)

The owner's decision after the reviewer's reading: for future holds the
ripple figure (RMS of the PD's answer, last 2 s against first 2 s) is
recorded with no pass or fail. A hold passes on the encoder figure (one
count either side) and the largest-answer figure (0.12 Nm), both
unchanged. Sitting 10's recorded miss stays a miss. The reviewer had
outlined a smaller change, an absolute allowance with the ratio kept;
the decision goes beyond it and is put to him before `tools/pd_hold.py`
is changed.

What it rests on is the ripple that an encoder flicker produces under
the law itself (candidate A: 8 Nm/rad, 0.25 Nm s/rad, velocity filter
3 ms, 1 ms updates):

| Readings | RMS of the answer |
|---|---|
| One isolated one-sample excursion to the next count | peak 0.108 Nm, sum of the squared command samples 0.01301 Nm^2 per excursion (0.00001301 Nm^2 s as a time integral at 1 ms) |
| Two adjacent counts, each reading independent, half on each | 0.0574 Nm |
| Two adjacent counts, alternating every sample, at 1 ms updates (the largest of the periodic patterns up to period 20 that were searched; 0.0620 Nm at 0.9 ms): a nominal benchmark, not a bound | 0.0612 Nm |
| Three counts, one-count steps, largest answer within 0.12 Nm | up to 0.085 Nm |
| A 13 Hz cycle between two counts; of one count either side | 0.027 Nm; 0.038 Nm |

- **The law reproduces the logs.** Replaying the logged readings and
  stamps through it gives the logged answer within 0.0001 Nm on every
  row of the three scored hold windows at candidate A.
- **Independent readings explain every window.** With p the share of
  readings on the neighbouring count, the predicted RMS is the encoder
  step times the square root of p(1 - p) G^2 + (Kp p)^2, G^2 being the
  excursion's energy over the squared step. Predicted against logged,
  first and last 2 s: 0.00674 and 0.01016 against 0.00675 and
  0.01015 Nm (sitting 10 positive, p 0.35 % and 0.80 %); 0.0408 and
  0.0378 against 0.0409 and 0.0380 Nm (negative, 15.0 % and 12.6 %);
  0.0564 and 0.0562 against 0.0566 and 0.0564 Nm (sitting 9, 41.4 % and
  40.3 %).
- **What that does and does not show.** The finding that stands is the
  one above: the independent-reading model predicts each window's RMS
  closely. The correlation between successive readings being off the
  reference's count is -0.005, -0.012 and +0.006 in the three holds,
  which agrees with independent readings and does not establish white
  noise or exclude a cycle: a repeating 0, 0, 1, 1 also has zero
  correlation at lag one over whole periods. Telling a periodic answer
  apart in a given run takes several lags or the spectrum. Where within
  a count the elbow sat is still not shown. (This bullet first read
  "the flicker is white"; corrected after the reviewer's second reading.)
- **Why the ratio misleads.** At low occupancy the ripple goes as the
  square root of p, so a drift of p by a factor of 2.25 moves the ratio
  to about 1.5: in the positive run p went from 0.35 % to 0.80 %. The
  factor is an approximation for small p only: from 10 % to 22.5 % the
  formula gives 0.0342 to 0.0477 Nm, a ratio of 1.39.
- **What is given up.** No hold is failed for a ripple that grows inside
  the window: the decision accepts that a growing or a sustained ripple
  can pass the two kept figures. A two-count jump does not always fail
  the largest-answer figure either: from rest, readings of 0, +1 and -1
  counts at intervals of 1.0 and 1.5 ms answer -0.108 and +0.119 Nm,
  both inside both figures (the reviewer's example; the filter's history
  and the sample timing decide). The number of two-count jumps stays in
  the report for that reason. While the readings stay on two adjacent counts the RMS
  cannot tell that growth from a drifting flicker (a 13 Hz cycle of one
  count either side reads 0.038 Nm, the negative run's observed ripple
  0.038 to 0.041 Nm). An allowance of 0.062 Nm with the ratio kept, the
  version inside the reviewer's outline, would still have failed a
  ripple above it that grew by more than 1.5 times: a hold on three
  counts.
- **Recorded beside the two figures:** the two spans' RMS and their
  ratio, with what the earlier rule's figure would have said; the
  readings off the reference's count in each span; and the number of
  two-count jumps, as before.
- **Scope.** The figures are for candidate A at 1 kHz. The largest-answer
  figure is tied to these gains too: one count of flicker already
  answers 0.108 Nm.

### Following a taught trajectory: a first look in simulation (2026-12-04)

The owner's target for this study: to reproduce, in current mode on the
1 kHz loop, a motion recorded by `x7_teach`. His reference for now is the
hand-taught motion of 2026-09-01 (14.0 s at 100 Hz, all seven arm
joints); he may record a quicker one.

**The reference is slow.** Smoothed over 50 ms, its fastest joint moves
at 0.87 rad/s (joint 5) and the elbow at 0.52 rad/s, with accelerations
up to 11 rad/s^2 (joint 5) and 5.8 rad/s^2 (elbow). The ranges are
large: 120 degrees on joint 0, 67 on the elbow, 54 on joint 5. So the
1.0 Nm cap and the 2 rad/s limits are not what stands in the way. What
does: a PD on all seven joints (one is held today), a reference that
moves (candidate A holds or steps), a motion stop measured from the
reference (it fires 30 degrees from the release posture), and the
friction.

**The exploration** (`elbow_track_explore_sim_test.cpp`, hidden cases,
no controller change): the elbow alone follows its own column of that
motion under candidate A's law, the other joints floating on their
friction, in the friction harness of the earlier screens (two-level dry
friction, one cycle of dead time, encoder quantization, a feedback gap
of 1 to 3 periods once in 100 cycles on average). The law is copied into the test with a reference that is a
function of time, and the copy gives JointPd's command exactly over
4,000 updates of a hold (difference 0 Nm, the cap acting in 2,293). The
column is smoothed (three five-frame moving averages) and interpolated
by cubic Hermite pieces. The reference's path comes from the
environment; the cases skip without it.

Tracking error of the true position, largest and RMS over the motion
[deg], breakaway 0.65 Nm, rotor 0.02 kg m^2:

| Playback | Sliding / breakaway | A alone | + friction feedforward | + inertia feedforward |
|---|---|---|---|---|
| x1 | 1.0 | 6.1 / 3.7 | 1.9 / 0.42 | 0.45 / 0.13 |
| x1 | 0.5 | 4.7 / 2.1 | 2.5 / 1.10 | 2.2 / 0.95 |
| x2 | 1.0 | 7.4 / 3.8 | 3.5 / 1.09 | 0.27 / 0.09 |
| x2 | 0.5 | 5.9 / 2.6 | 4.6 / 1.55 | 1.4 / 0.34 |
| x3 | 1.0 | 9.6 / 4.1 | 4.9 / 1.60 | 0.24 / 0.09 |
| x3 | 0.5 | 7.3 / 2.9 | 5.9 / 2.08 | 0.34 / 0.11 |

The friction feedforward is the sliding level times the sign of the
reference's rate (blended over 0.02 rad/s), the inertia feedforward the
elbow's inertia (0.031 kg m^2 of link plus the rotor) times the
reference's acceleration; both are added outside the cap and both use
the simulator's own values here.

- **Candidate A alone follows in jerks.** The elbow is held by its
  friction for 29 to 59 % of the time the reference moves, and lags by
  3.3 to 8.3 degrees at the recorded speed over breakaway levels of 0.4
  to 0.9 Nm (13 degrees at twice the speed with 0.9 Nm, the cap acting
  in 1,909 updates). For comparison, the servo's own position mode
  followed this motion on the arm within 6 degrees (2026-09-01).
- **A friction feedforward removes most of it** when the level is right
  and sliding costs what breakaway does: 1.9 degrees at every breakaway
  level. With the level 30 % low or high the largest error is 2.3 to
  4.4 degrees at the recorded speed; too high makes more slips and
  higher speeds than too low.
- **What is left grows with speed and is the inertia's.** With both
  feedforwards the error stays under one degree up to three times the
  recorded speed for rotors of 0.005 to 0.05 kg m^2, when sliding costs
  what breakaway does. The feedback then needs 0.10 to 0.21 Nm of its
  1.0 Nm.
- **A breakaway level above the sliding level stays visible at low
  speed** (2.2 degrees at x1): the feedforward carries the sliding
  level only, and the elbow sticks at each reversal and at the end.
- **At the end the elbow rests where its friction holds it,** up to 4.4
  degrees from the reference in these runs (the breakaway level over
  the stiffness is 4.7 degrees at 0.65 Nm): the law has no integral
  term, as decided.
- **The motion stop as built ends every run,** on the elbow's
  displacement, when the reference passes 30 degrees from the release
  posture. On speed, the elbow's 50 ms mean over the whole run reaches
  1.0 rad/s at the recorded speed, where the reference's own peak is
  0.5; at twice it reaches 1.7, and 2.02 with a friction feedforward
  30 % too high, above the stop's 2 rad/s; at three times 1.96 without
  the inertia feedforward. With both feedforwards it stays at 0.75, 1.02
  and 1.50, near the reference's own. (Corrected: the first figures
  came from the stop's own maximum, which freezes when the stop
  latches; these are from a second instance whose limits never act.)

Not covered: the other joints do not move, so no coupling between
joints acts; the friction is two-level and the same in both directions
(the breakaway probe found the lifting direction harder); the gravity
term is the simulator's own; the feedforwards know the simulator's
values except in the 30 % cases; the flexible joint is not in these
runs. Nothing here has run on the arm.

### The reviewer's reading of the ripple decision and the wording (2026-12-04)

He verified the two corrections to the sitting 10 record and has no
objection to the ripple figure being recorded with no pass or fail for
future holds at candidate A. He replayed the three archived holds through
the law himself (largest difference from the logged answer in a scored
window 0.000076 Nm) and reproduced the post-step figures.

- **One more console edit, made as he worded it.** The step run's
  sentence about its automatic end told the operator to stay ready to
  catch the arm, and the marker's line said the torque "is off only once
  `RUN OVER` is printed", which confuses the event with its
  confirmation. The step run now says `A timeout also requests shutdown.
  Treat the arm as powered until RUN OVER confirms torque-off.`, and the
  marker's line `it requests shutdown; treat the arm as powered until
  RUN OVER confirms torque-off`. The hold's own wording is unchanged
  (there the operator has taken hold of the arm before the second
  ENTER). The emulator test asserts both lines and refuses the old ones.
- **Four qualifications of the derivation,** all taken into the section
  above: the correlation at lag one neither establishes white noise nor
  excludes a cycle; the factor of 2.25 holds at low occupancy only;
  0.062 Nm is a nominal benchmark, and 0.01301 Nm^2 is a sum of squared
  samples; a two-count jump does not always fail the largest-answer
  figure.
- **The scorer names its rule.** `tools/pd_hold.py` takes `--rule`:
  `2026-12-04` (the default: the encoder and largest-answer figures
  decide, the ripple figure is recorded) and `2026-12-03` (all three
  decide). Sitting 10's positive hold, replayed under `--rule
  2026-12-03`, still returns its recorded MISS (ratio 1.5042); under the
  default it passes, with the figure's outcome printed as `would be NOT
  MET`. Both rules print the readings off the reference's count in the
  first and last 2 s (7 and 16 of 2,000 there). The earlier rule's
  output is unchanged but for the rule's line and that one, compared on
  69 logs in text and JSON.
- **A crash found on the way, fixed.** A run that ended before the last
  2 s of the window, with a nonzero answer in the first 2 s, raised an
  error in the tool in place of INDETERMINATE (a motion stop inside the
  window does this), and an error's exit status reads as a MISS to a
  script. No scored run was affected: sittings 9 and 10 ran through
  their windows.

### Seven joints follow the taught motion: simulation (2026-12-04)

The owner's go for the next step: PD on every arm joint with a
feedforward along the reference, all seven joints on the taught motion.

**The law** (in `arm_track_explore_sim_test.cpp`, hidden cases, no
controller change; per joint, the reference being the taught posture
`q_d` with its rate and acceleration):

```text
tau = g(q)                                             gravity, at the measured posture
    + clamp(ramp (Kp (q_d - q) + Kd (dq_d - v)), cap)  candidate A's feedback
    + ramp (ID(q_d, dq_d, ddq_d) - g(q_d)              the model's inertia and coupling
            + J_rotor ddq_d                            the rotor's reflected inertia
            + F tanh(dq_d / 0.02))                     the sliding friction
```

**This is the computed torque method that `ComputedTorque` implements**
(the inverse dynamics along the desired trajectory plus a PD in torque
space, see [the theory page](../theory/computed-torque.md)), with five
differences, each from what this study or the earlier campaign found:

| | `ComputedTorque` as run by `x7_track` | Here |
|---|---|---|
| Loop | 100 or 200 Hz, about two cycles of delay | 1 kHz, one cycle |
| Velocity in the D term | the servo's own estimate (about 50 ms behind) | differences of the position, 3 ms filter |
| Feedback | 20 Nm/rad on every joint, no limit | candidate A, capped at 1.0 Nm |
| Gravity | at the reference posture | at the measured posture |
| Feedforward | the chain model alone | the model, the rotor's inertia and the friction |

The chain model carries neither the rotor's inertia nor the friction,
and here those two are most of the torque: the links' own inertia about
the seven axes is 0.0001 to 0.13 kg m^2 along the motion, against a
rotor assumed between 0.005 and 0.05, and the model's dynamic term peaks
at 0.19 Nm at the recorded speed against friction levels of 0.05 to
1.5 Nm. The earlier campaign's law left both to the feedback.

**The feedback gains are candidate A's on all seven joints** (8 Nm/rad,
0.25 Nm s/rad, capped at 1.0 Nm). Only the elbow's have passed the
flexible-joint screen and run on the arm. The harness is the elbow
exploration's (dry friction with sticking on every joint, breakaway 1.5,
1.5, 0.6, 0.65, 0.05, 0.2 and 0.2 Nm, one cycle of dead time, encoder
quantization, feedback gaps), every arm joint without the simulator's
numeric damping. The law's copy gives `JointPd`'s command exactly on a
hold of seven joints (4,000 updates, difference 0 Nm). The law's three
model evaluations take 5 microseconds per update on this host.

Error of the hand's position (the gripper base against where the
reference puts it), largest and RMS [mm], and the largest joint error
[deg], over the motion:

| Case | x1 | x2 | x3 |
|---|---|---|---|
| A alone | 546 / 373, 114 | 545 / 373, 114 | 550 / 373, 114 |
| A + friction | 11.5 / 3.3, 1.6 | 13.3 / 7.1, 4.4 | 30.5 / 12.7, 8.5 |
| A + friction + model | 5.1 / 2.2, 1.6 | 6.0 / 3.1, 4.5 | 8.9 / 3.8, 8.6 |
| A + friction + model + rotor | 4.8 / 2.3, 0.7 | 3.0 / 1.3, 0.4 | 2.1 / 0.9, 0.5 |
| the same, friction 30 % low | 33.7 / 22.8, 4.5 | 34.5 / 21.8, 5.8 | 31.8 / 21.3, 5.9 |
| the same, friction 30 % high | 59.1 / 30.4, 7.0 | 66.0 / 31.9, 7.3 | 67.2 / 33.9, 7.4 |
| the same, sliding at half the breakaway | 37.8 / 20.4, 5.7 | 29.4 / 15.9, 4.3 | 19.4 / 7.4, 2.9 |
| the same, true rotor 0.005 (0.02 assumed) | 6.0 / 2.4, 1.0 | 5.4 / 2.2, 3.0 | 6.1 / 2.8, 11.1 |
| the same, true rotor 0.05 (0.02 assumed) | 5.1 / 2.6, 2.2 | 8.6 / 3.5, 5.7 | 12.1 / 5.4, 6.1 |
| the same, model mass 10 % low | 17.4 / 11.7, 2.1 | 18.6 / 11.9, 2.0 | 19.6 / 11.8, 2.1 |
| the same, model mass 10 % high | 17.5 / 11.7, 2.1 | 20.3 / 12.0, 2.2 | 19.9 / 11.6, 2.1 |

- **Without a friction feedforward the two shoulder joints never
  move:** their breakaway level here (1.5 Nm) is above the feedback's
  1.0 Nm cap, and the hand ends half a metre from its place.
- **With the three feedforward terms the hand stays within 5 mm** and
  every joint within 0.8 degrees, up to three times the recorded speed;
  the feedback then uses 0.1 to 0.2 Nm of its 1.0 Nm and its cap never
  acts.
- **The friction level is what the result hangs on.** 30 % off on every
  joint puts the hand 3 to 7 cm away and the shoulder joints 4 to 7
  degrees, too high being worse than too low (the cap then acts, for up
  to 0.3 s in a run). A breakaway level twice the sliding level costs 2
  to 4 cm.
- **The rotor's inertia matters on the wrist joints at speed.** Joint 5
  has almost no link inertia (0.0005 kg m^2) and the reference's largest
  acceleration (10 rad/s^2 at x1, 90 at x3): with the rotor four times
  lighter than assumed it overshoots by 11 degrees at x3 and its 50 ms
  mean speed reaches 4.6 rad/s against the reference's 2.6.
- **A gravity model 10 % off costs about 2 degrees on the shoulder's
  lifting joint** and 12 mm RMS at the hand, at every speed: it is
  carried by the feedback's stiffness alone (no integral term).
- **At the end the joints rest where friction leaves them:** up to 0.8
  degrees with the right friction level, up to 4 degrees with a wrong
  one.
- **The motion stop as built ends every run** on joint 0's displacement,
  6.1 s into the x1 run. Measured from the reference instead, the
  largest reading error is 0.7 degrees in the nominal case, 7.3 with a
  wrong friction level and 11 with the light rotor at x3 (114 where the
  shoulder never moved). On
  speed: the reference's own peak is 0.86 rad/s (joint 5) at x1, 1.72 at
  x2 and 2.58 at x3, so a 2 rad/s limit ends a faithful x3 run.

Not covered: the flexible joint (no gains but the elbow's are screened);
friction that differs by direction or with the posture; a gravity model
wrong in shape and not only in scale; the gripper; the taught motion's
first frame against the posture the arm is released in (here they are
the same). Nothing here has run on the arm.

**What the arm's own log of this motion says about the friction.** The
servo's position mode followed the taught motion on the arm on
2026-09-01, and that run's log carries each joint's measured torque (from
the servo's current reading, 100 Hz). Against the model along the
measured motion (the same hidden test file writes the gravity term and
the dynamic term per frame), the torque left over, by direction of
motion, in the torque units of this study's configuration:

| Joint | Moving positive | Moving negative | Half the difference |
|---|---|---|---|
| 0 (shoulder pan) | +0.02 Nm | +0.00 Nm | 0.01 Nm |
| 1 (shoulder lift) | +0.94 Nm | -0.57 Nm | 0.75 Nm |
| 2 (upper-arm twist) | +0.02 Nm | -0.03 Nm | 0.03 Nm |
| 3 (elbow) | +0.44 Nm | -0.51 Nm | 0.48 Nm |
| 4 (lower-arm twist) | -0.01 Nm | +0.00 Nm | none seen |
| 5 (lower-arm revolute part) | +0.10 Nm | -0.04 Nm | 0.07 Nm |
| 6 (wrist joint) | (no rows) | +0.00 Nm | not seen |

- **The elbow's 0.48 Nm agrees with the breakaway probe** in current
  mode (0.4 to 0.9 Nm over sittings 7 and 8), which gives the reading
  some standing on a loaded joint.
- **The two joints that carry the arm's weight show friction; the
  others show next to none.** That is what a gear friction growing with
  the transmitted torque would look like, and also what a current
  reading that is poor at small currents would look like. The log
  cannot tell the two apart, and the 1.5, 0.6 and 0.2 Nm that the
  screens assume on the unloaded joints have no measurement behind them
  either way.
- **A fit of the gravity scale, the rotor's inertia and a viscous term**
  to the same rows is badly conditioned (the two directions are unevenly
  filled and the gravity term barely varies) and is not used.

The seven-joint cases again with friction on the two loaded joints only
(0.75 and 0.5 Nm, 0.01 to 0.07 Nm elsewhere), hand error largest and RMS
[mm] and largest joint error [deg]:

| Case | x1 | x2 | x3 |
|---|---|---|---|
| A alone | 55 / 30, 6.8 | 56 / 29, 6.7 | 51 / 30, 10.8 |
| A + model + rotor (no friction term) | 50 / 29, 6.4 | 49 / 28, 6.7 | 46 / 28, 6.8 |
| A + friction + model + rotor | 4.4 / 1.7, 0.6 | 2.8 / 1.0, 0.3 | 1.7 / 0.7, 0.5 |
| the same, friction 30 % low | 18 / 10, 2.2 | 23 / 11, 2.5 | 20 / 12, 2.9 |
| the same, friction 30 % high | 28 / 11, 3.5 | 33 / 14, 3.6 | 31 / 15, 3.3 |
| the same, true rotor 0.005 (0.02 assumed) | 4.8 / 1.8, 1.1 | 5.3 / 1.9, 3.6 | 5.9 / 2.7, 15.0 |
| the same, true rotor 0.05 (0.02 assumed) | 4.6 / 2.1, 2.5 | 7.3 / 2.9, 6.6 | 11.6 / 5.1, 6.7 |
| the same, model mass 10 % low | 17 / 12, 2.0 | 19 / 12, 2.0 | 20 / 12, 2.1 |

- **With this friction candidate A alone follows,** 5 to 7 degrees
  behind on the two loaded joints (they are held by their friction for
  two thirds of the time their reference moves) and the hand 5 cm off;
  the joints without friction follow within 1.7 degrees at the recorded
  speed and do not ring.
- **The conclusions above stand:** the friction term on the loaded
  joints is what brings the hand from centimetres to millimetres, a
  30 % error in it costs 2 to 3 cm, and the rotor's value decides joint
  5 at speed (15 degrees and 5.5 rad/s at x3 with the light
  rotor).

### The owner's decisions for tracking runs (2026-12-04)

Taken before anything is built; the design goes to the reviewer before
the arm.

- **No positional stop in a tracking run:** neither an error from the
  reference nor the 30 degrees from the release posture. His reasons:
  how large the error will be cannot be known before a run, and a motion
  that goes on with an error is safer than one that ends suddenly (a
  stop switches the torque off and the arm goes limp).
- **A speed stop only:** the 50 ms mean speed of any arm joint above
  4 rad/s ends the run as today. The value is a setting, to be revisited
  after the first runs on the arm. In the seven-joint simulation the
  fastest 50 ms mean is 1.29 rad/s at the recorded speed and 2.59 at
  twice, over every case; at three times a faithful run reaches 2.50
  and the cases with a rotor four times lighter than assumed 4.6 and
  5.5 (joint 5, overshooting by 11 to 15 degrees). The configuration's
  velocity limit is 4.82 rad/s on every joint; nothing enforces it in
  current mode. Hold and step runs keep their rule (30 degrees,
  2 rad/s).
- **The release posture must not ask for a large acceleration.** His
  concern: released far from the motion's first frame, a controller
  that takes the first frame as its reference asks for a violent move.
  So a home move comes before the taught motion.
- **Current mode for all of it,** not a home move in position mode
  followed by a switch (what `x7_track` does). The reasons: a servo
  changes its operating mode with the torque off only, and after a home
  move nobody supports the arm during that switch; position mode pushes
  up to its current limit against an obstacle where the capped feedback
  stalls; and a home move is the same moving reference the tracking
  needs. What is given up: position mode arrives within a fraction of a
  degree whatever the friction, and current mode with no integral term
  can rest short of the first frame.
- **The procedure:**
    1. A minimum-jerk home move from the measured release posture, at
       rest, to the motion's first frame, its duration set by the
       distance so that the peak speed stays at 0.25 rad/s (the value
       `x7_follow` homes with), then about one second at rest.
    2. An arrival check: the taught motion starts only if every
       controlled joint is within a tolerance of the first frame;
       otherwise the arm keeps holding where it is and the console says
       so. It does not go limp. The tolerance is proposed after the
       home move has been simulated.
    3. The taught motion, the speed stop being the only motion stop,
       active during the home move as well.
- **The first run on the arm** is the elbow alone on its own column of
  the taught motion, the other six joints floating as in the sittings
  so far.

### The reviewer's reading of the tracking plan, and the owner's two answers (2026-12-04)

The reviewer closed his three items from sitting 10 and supported the
home move in current mode and the elbow first. One phrase he still
found in the record (the negative run's "white flicker") now reads
"observed ripple". Before the first powered tracking run he asked for
four things:

1. **Loss of tracking while the arm stays powered.** A speed stop alone
   does not see a joint that never starts (114 degrees of error in the
   seven-joint simulation), and at 4 rad/s its 50 ms window is 11.5
   degrees of travel. He asked for the first run's threshold from that
   run's simulated envelope, and for a persistent lack of progress to
   suspend the reference and end in a tested, bounded hold.
2. **A bound on what the moving reference adds.** The 1.0 Nm cap acts on
   the feedback; the feedforward is added after it, and a stalled joint
   keeps receiving the friction term of the desired velocity. He asked
   for a joint's limit on the combined non-gravity command, the gravity
   headroom, the components in the log, and the bound shown on a
   stalled joint and at a reversal.
3. **The home move:** an acceleration bound in its duration, position
   and low measured velocity throughout the arrival dwell, and an
   explicit playback origin (not re-anchored on a short arrival), with
   a short arrival, a refusal and an accepted hand-over tested.
4. **The real first configuration:** the elbow alone with six joints
   floating at their measured postures, only the elbow receiving
   tracking effort; and position, rate and acceleration of the
   reference from one trajectory.

Before a second joint is held: its own flexible screen (near-zero
friction included) and a stationary hold on the arm first.

Item 1 touched the owner's decision that a tracking run has no rule on
position. Asked, he decided:

- **A hold on a gross loss of tracking.** A joint that stays far behind
  its moving reference (about 20 degrees for about 0.5 s, the numbers to
  be settled after simulation) ends the track in a hold where the arm
  is. The arm stays powered; nothing goes limp.
- **2 rad/s as the speed stop of the first elbow run only.** The default
  stays 4 rad/s, to be revisited after results on the arm.

### The tracking controller as built, and the elbow alone in simulation (2026-12-04)

**The reference** is `model::SplineTrajectory`: the recording's frames,
smoothed (three zero-phase five-frame averages), then one cubic spline
at rest at both ends. Position, rate and acceleration are the spline's
value and its two derivatives, so they agree everywhere and the
acceleration is continuous. Each end is extended by 0.2 s of its own
frame first: the taught motion starts while the hand is already moving
the elbow (a count every three frames from the first frame on), which
without the rests made the hand-over jump by 0.29 Nm.

**The controller** is `JointPd::startTrack`, on every joint the PD
holds; the other joints get gravity compensation alone.

| Stage | Reference | Ends when |
|---|---|---|
| wait | the release posture | 3 s after the release marker |
| home move | minimum-jerk to the motion's first frame, peak 0.25 rad/s and 1 rad/s^2 | its duration is over |
| rest | the first frame | 1 s later: the arrival is decided |
| motion | the spline, on its own absolute positions | its duration is over |
| done | the last frame | the run ends |

- **Arrival:** in every update of the rest's last 0.5 s the joint reads
  within 5 degrees of the first frame and its velocity estimate stays
  under 0.5 rad/s. Otherwise the motion never starts and the reference
  becomes the reading of that moment: the arm keeps holding where it
  is. The estimate is a 3 ms low-pass of encoder differences, in which
  one count of flicker alone reads 0.38 rad/s, so the speed bound tells
  a joint in transit from one at rest and no more; the position kept
  over the whole dwell is what shows rest.
- **Loss:** while the reference moves, a joint more than 20 degrees off
  it in every update over 0.5 s ends the track: every held joint's
  reference becomes its own reading, at rest. The error that had built
  up is dropped, not chased.
- **The command** of a held joint:

```text
tau = g(q) + clamp( clamp(ramp (Kp (q_d - q) + Kd (dq_d - v)), 1.0 Nm)
                    + ramp clamp(model + J_rotor ddq_d + F tanh(dq_d / 0.02), 1.0 Nm),
                    1.5 Nm )
model = ID(q_p, dq_p, ddq_p) - g(q_p)
```

  with the posture `q_p` taking the held joints at their reference and
  every other joint where it reads, at rest (zero rate and
  acceleration). For the elbow: `J_rotor` 0.02 kg m^2, `F` 0.5 Nm (0.48
  in the arm's position-mode log, 0.4 to 0.9 in the breakaway probe).
  The largest gravity torque on the elbow along the taught motion is
  1.32 Nm; with the 1.5 Nm limit that leaves 1.2 Nm to the 4.0 Nm
  effort limit.
- **Refused before it starts:** a start time in the past, a first frame
  that is not finite. A value that is not finite later ends the track
  on the references of the update before.
- The settings are `elbow_pd::kTrack*` in `crane_x7_tuning.hpp`,
  candidates until the reviewer has read them.

**Simulation** (`tests/integration/elbow_track_sim_test.cpp`): the elbow
alone under candidate A, six joints floating, dry friction with
sticking, one cycle of dead time, quantization, feedback gaps. The
cases ctest runs use a motion made in the test; the tables below are
the taught motion (hidden cases, the reference being private data).

The taught motion, 54 runs (breakaway 0.4, 0.65, 0.9 Nm; sliding equal
to it or half; rotor 0.005, 0.02, 0.05 kg m^2; released 5, -45 and 60
degrees from the first frame). Every run completes.

| Breakaway [Nm], sliding ratio | Arrival error [deg] | Tracking error, largest [deg] | RMS [deg] | Fastest 50 ms mean [rad/s] | Added to gravity [Nm] |
|---|---|---|---|---|---|
| 0.40, 1.0 | 0.9 | 2.1 | 0.9 | 0.72 | 0.96 |
| 0.40, 0.5 | 2.2 | 5.7 | 2.5 | 1.20 | 1.25 |
| 0.65, 1.0 | 1.8 | 2.5 | 1.1 | 0.57 | 0.93 |
| 0.65, 0.5 | 2.3 | 3.4 | 1.6 | 0.88 | 1.06 |
| 0.90, 1.0 | 3.6 | 4.7 | 2.6 | 0.63 | 1.20 |
| 0.90, 0.5 | 3.2 | 3.2 | 1.7 | 0.93 | 1.03 |

- Neither bound acts in any of them (feedback at most 0.88 Nm, the
  feedforward 0.77 Nm). The command changes by at most 0.18 Nm between
  two updates (one encoder count is answered with 0.11 Nm), and by
  0.000 Nm into the motion's first update.
- In every update of every run the other seven commands equal gravity
  compensation's to the bit.
- Without the feedforward the same home move arrives 2.8, 4.7 and 6.4
  degrees short at the three friction levels; the last is refused by
  the arrival check and holds.

When the elbow cannot follow:

| Case | End | What then |
|---|---|---|
| friction beyond the effort limit, from the first frame | loss in the motion, 22 degrees behind | holds; no travel, no feedback left |
| the same, released 45 degrees off | loss in the home move, 27 degrees behind | holds |
| a hand stops the elbow in the motion (three moments) | loss in two of three | the elbow stays when the hand opens |
| the same with the watch off | the motion goes on | the freed elbow catches up at up to 2.9 rad/s |
| a hand keeps the elbow short of the first frame (made motion) | arrival refused | holds, and stays when the hand opens |

While stuck the command is at the 1.5 Nm limit and never beyond it.

**What the 20 degree watch leaves possible.** In one of the three hand
cases the elbow was never 20 degrees behind for 0.5 s; it was freed
with a stored error and caught up at 2.9 rad/s. The catch-up speed
against the error a hand leaves (84 runs, watch off, the friction range
above):

| Error left [deg] | Catch-up, fastest 50 ms mean [rad/s] |
|---|---|
| under 5 | up to 1.3 |
| 5 to 8 | up to 1.5 |
| 8 to 11 | up to 2.3 |
| 11 to 14 | up to 2.6 |
| 17 to 20 | up to 2.9 |
| 20 to 25 | up to 3.9 |

The feedback is at its cap from 7.2 degrees on, so beyond that the
elbow is pushed with the same torque whatever the error and nothing
brakes it until it is close. A watch at 20 degrees for 0.5 s therefore
bounds what a block can store, and does not keep a freed elbow under
the first run's 2 rad/s. It needs a block that lets go; a free arm
stores no such error in these runs (the largest is 5.7 degrees).

**Not shown:** the model's shape wrong, friction that differs by
direction, the gripper, any joint but the elbow under a PD, and
everything on the arm.

### The run mode for the elbow's first tracking run (2026-12-04)

`x7_pd --joint elbow --level A --track FILE.zvs [--speed-stop X]
--evaluation-time W` runs candidate A with the track above, on the
reply-paced loop only. Nothing ran on the arm.

**Refused before the log exists and before any bus contact:** a file
that does not load or is not evenly spaced; a motion within 10 degrees
of the model's joint limits; a reference faster than half the speed
stop; a window too short for the wait, the shortest home move, the
rest, the motion and 1 s after it. The same clearance is checked against
the servo's own limits right after the activation (they are known only
then): the program runs its verified shutdown and exits 1, with the arm
held in position mode for that moment, as at every start. At the release
marker the track is refused, and the run stays a hold, when the release
posture is outside the limits or the home move from it does not fit the
window.

**The stop** is on speed alone (any arm joint, 50 ms mean), at 4 rad/s or
the `--speed-stop` value (0.5 to 4; up to 6 since sitting 21). There is no
stop on displacement.

**The log** gains a `# track:` line (the file's SHA-256, never its name,
and every setting), nine columns (the reference's acceleration, the
feedforward's three terms, their bounded sum, the torque applied, the two
bounds' flags, the track's state) and a `# track_summary:` line.
`check_float_log.py --pd` recomputes the state machine with its times,
the reference per state, the law, both bounds, the elbow's request as
gravity plus the applied torque, the arrival and loss watches, and the
summary. It cannot check the feedforward's model term or the reference
against the recorded file. `tools/pd_track.py` prints a plain report of
one log, with no verdict: no criteria are set for a tracking run yet.

**For the taught motion** (1405 frames, 14.44 s with its rests; the elbow
between -115.4 and -48.5 degrees, first -70.8, last -113.2; peak
reference speed 0.50 rad/s) the window must be at least 19.44 s plus the
home move; 35 s leaves room for a home move of up to 119 degrees.

**One more figure from the simulation:** in the 54 runs none of the six
floating joints moves by one encoder count, with the friction assumed
for them (1.5 Nm at the two shoulder joints, more than the 0.75 Nm seen
on the arm's shoulder lift). The fastest 50 ms mean in the table above
is the elbow's.

**State:** the operator's build at `1bc26cf`, full suite 841 of 842; the
one failure was the emulator test's new speed-stop case, whose emulated
ramp put the stop within about 30 ms of the arrival watch's first update
(the checker accepted the log; the expected text covered one side). The
ramp was moved 0.25 s earlier (`01bcdf5`, no check changed) and the
emulator test passed in both builds.

### Sitting 11: the elbow alone follows the taught motion on the arm (2026-12-04)

One powered run, `t1-track.csv`: `x7_pd --joint elbow --level A --track`
on the taught motion at its recorded speed, `--speed-stop 2`, a 35 s
window, on the operator's build at `1bc26cf`. The owner saw and heard
nothing unusual. The run was made before the reviewer's reply to the
controller and run-mode notes had arrived (an oversight); his reading is
in the next section.

**Outcome:** completed. `check_float_log.py --pd` accepts the log. The
release was 26.3 degrees from the motion's first posture; the home move
took 3.44 s.

| Figure | T1 | Simulation, 54 runs |
|---|---|---|
| Home move: largest error | 3.6 deg | |
| Arrival error | +1.05 deg (12 counts) | up to 3.6 deg |
| Tracking error, largest | 4.86 deg | up to 5.7 deg |
| Tracking error, RMS | 2.02 deg | 0.9 to 2.6 deg |
| Fastest 50 ms mean, any arm joint | 0.83 rad/s (stop at 2) | up to 1.2 rad/s |
| Elbow, peak 10 ms encoder speed | 1.23 rad/s | |
| Feedback, largest | 0.80 Nm (cap 1.0) | up to 0.88 Nm |
| Feedforward, largest | 0.77 Nm (bound 1.0) | up to 0.77 Nm |
| Applied beyond gravity, largest | 0.83 Nm (limit 1.5) | up to 1.25 Nm |
| Largest change of the command in one update | 0.21 Nm (two counts) | up to 0.18 Nm |
| Rows with a bound acting | 0 | 0 |
| Hand-over into the motion | 0.000 Nm | 0.000 Nm |
| Residual after the motion | 0.07 deg | |

- Loop: 1000.04 Hz, no read or write failure, largest interval 1.19 ms.
- The elbow read between 45.6 and 115.1 degrees of bend, against a
  commanded 48.5 to 115.4.
- The other joints: the shoulder lift moved 0.8 degrees during the
  motion, the rest 0.3 degrees or less.
- The torque-off probe before the run had one read timeout, recovered
  (one 5 ms period), while the host was doing other work.

**What the log says about the friction feedforward** (0.5 Nm, blended
over 0.02 rad/s):

- The elbow leads its reference while it moves: 3.0 degrees on average
  moving positive, 1.5 moving negative. The feedback spends 0.3 to
  0.4 Nm holding it back.
- From the torque applied while moving in each direction, with the model
  and rotor terms taken off, sliding friction reads as about 0.18 Nm and
  the gravity model is off by about -0.12 Nm. The 0.5 Nm was chosen from
  breakaway figures, which sliding friction is below.
- The largest error is where the reference nearly pauses (18.7 to
  19.7 s): its speed wobbles around zero within 0.1 rad/s, the friction
  term goes from -0.5 to +0.5 Nm and back with it (ten such reversals in
  the motion), and the elbow goes 4.7 degrees ahead and then 3.4 behind,
  at up to 1.2 rad/s over 10 ms. The owner saw it and did not find it a
  problem.

### The reviewer's reading of the tracking controller, run mode and run sheet (2026-12-04)

He accepts the controller as answering his four items, and candidate A,
the 20 degree / 0.5 s loss hold and the 2 rad/s speed stop as candidates
for one elbow run at the recorded speed. He would have held the sitting
for three corrections; all are made, after the run:

1. **The run sheet called the arm limp before the shutdown is
   verified.** ENTER, the timeout and a motion stop only start the
   shutdown, and the refusal before `READY` exits 1 after a clean or a
   failed one. The sheet now says powered until `RUN OVER` everywhere,
   with one rule for `SHUTDOWN FAULT`, and lists a refused track as a
   powered hold.
2. **48 to 115 degrees is the commanded sweep, not where the forearm
   stays.** His replay of an ordinary run reached 46.4 to 117.4 degrees
   (T1: 45.6 at the open end). The sheet now asks for space beyond the
   commanded sweep and describes the visual reason to cut the power
   separately.
3. **`pd_track.py` printed `COMPLETED` for a run that ended on a motion
   stop in the final hold, and for a motion that ended on a bad
   sample.** Fixed in `b77696d`: a fired stop is the outcome in every
   case, and a bad sample is its own outcome.

**On the loss watch:** in the simulated block that passed the watch, the
elbow was let go 21.6 degrees behind (over 20 degrees for less than
0.5 s). With the run's speed stop watching, it tripped 147 ms after the
release at 2.015 rad/s, the elbow 10.2 degrees on by then. The 2.9 rad/s
recorded above is the peak when the simulation goes on past that trip.
A watch of 12 degrees for 0.3 s would need its own replay before a
catch-up bound is named for it.

### The friction feedforward lowered to the sliding friction (2026-12-04)

After sitting 11 the owner decided to lower the feedforward's friction
level. `kTrackFfFrictionNm` goes from 0.5 to 0.2 Nm (`da464d3`); the
blend speed stays 0.02 rad/s. Nothing ran on the arm at the new level.

**The simulation reproduces sitting 11 at the old level.** A plant with
a 0.48 Nm breakaway and 0.19 Nm of sliding friction, released as in T1:

| Figure | T1 on the arm | Simulated, level 0.5 | Simulated, level 0.2 |
|---|---|---|---|
| Home move: largest error [deg] | 3.6 | 3.4 | 1.8 |
| Arrival error [deg] | +1.05 | +1.89 | -0.16 |
| Tracking error, largest [deg] | 4.86 | 4.83 | 1.97 |
| Tracking error, RMS [deg] | 2.02 | 2.36 | 0.69 |
| Fastest 50 ms mean [rad/s] | 0.83 | 1.08 | 0.63 |
| Feedback, largest [Nm] | 0.80 | 0.78 | 0.32 |
| Mean error along the travel [deg] | +1.9 | +2.25 | -0.04 |

**The blend speed:** on the same plant at 0.2 Nm, blends of 0.02, 0.05,
0.1 and 0.2 rad/s give a largest error of 2.0, 2.2, 2.0 and 2.4 degrees
and an arrival error of 0.2, 0.6, 1.0 and 1.3 degrees. A wider blend
gains nothing and costs arrival accuracy, so it is left as it was. In
simulation the to-and-fro at the near-pause is gone at 0.2 Nm: the
term's whole swing (0.4 Nm) is under the breakaway.

**What the lower level costs:** the 54 runs of the taught motion again.

| Breakaway [Nm], sliding ratio | Completed | Arrival error [deg] | Tracking error, largest [deg] | RMS [deg] | Fastest 50 ms mean [rad/s] |
|---|---|---|---|---|---|
| 0.40, 0.5 | 9 of 9 | 1.0 | 1.6 | 0.5 | 0.63 |
| 0.40, 1.0 | 9 of 9 | 2.0 | 3.1 | 1.4 | 0.60 |
| 0.65, 0.5 | 9 of 9 | 1.4 | 3.4 | 1.4 | 0.78 |
| 0.65, 1.0 | 9 of 9 | 3.7 | 4.9 | 2.9 | 0.63 |
| 0.90, 0.5 | 6 of 9 | 5.0 | 6.0 | 2.4 | 0.96 |
| 0.90, 1.0 | 0 of 9 | 5.5 | | | |

The 12 runs that do not complete end `NOT ARRIVED`: the home move stops
more than 5 degrees short and the elbow holds there, powered. At 0.5 Nm
all 54 completed. The level is now the friction sitting 11 measured; an
elbow with 0.9 Nm of sliding friction would be refused at the arrival.

**The effort limit no longer acts in a stalled case.** A stalled elbow
is pushed with the feedback's cap plus the feedforward, 1.24 Nm in the
simulated and emulated cases, inside the 1.5 Nm limit (at 0.5 Nm those
cases reached it). Their tests now assert the cap, a sum above it and
the limit not acting; the limit's clamp stays shown by the unit tests on
the law. Whether the limit should follow the level is put to the
reviewer and the owner; it is unchanged.

**The checker** accepts 0.5 as an earlier declared level (sitting 11's
log still passes) and checks the rows against the level the log
declares. **The simulated acceptance cases** take the elbow as sitting
11 reads it, with one case for a stickier plant (0.65 Nm sliding:
completed, 5.2 degrees, the feedback inside its cap).

**State:** the operator's build rebuilt at `da464d3`, no errors or
warnings; full suite there 843 of 843.

### The reviewer's reading of sitting 11 and of the lowered level (2026-12-04)

The reviewer read MESSAGE-18, the archived log and the repeat's run
sheet. His verification was offline and focused; he did not rerun the
full suite or operate the arm.

**The three corrections:** the sweep and the report's outcome are closed.
The shutdown wording is closed for a live run, with one path left open:
the refusal against the servo's limits before `READY` ran the verified
shutdown and returned without printing anything, so a sheet that says
"powered until `RUN OVER`" gave the operator nothing to wait for there.

**Sitting 11's figures reproduced by him:** 4.86 degrees peak and 2.02
degrees RMS over 14,441 tracking rows, 0.83 rad/s as the fastest 50 ms
mean, 0.833 Nm as the largest command beyond gravity, no bound and no
limiter acting, 1000.04 Hz with no read or write failure and a 1.191 ms
largest interval.

**His reading of the friction term:**

- On rows with the reference faster than 0.1 rad/s the elbow led by
  2.92 degrees in positive travel and 1.48 in negative, the feedback at
  -0.414 and +0.203 Nm on average: the feedback opposed the friction
  term throughout.
- The directional half-difference of the commanded torque beyond
  gravity, less the model and rotor terms, is 0.191 Nm (0.184 Nm above
  0.2 rad/s). The 0.2 Nm level is therefore an effective compensation
  estimate from that run, not a measurement of sliding friction.
- The directional offset is not to be assigned to the gravity model
  alone: it can hold posture, inertia-model error and differences
  between the two passes.
- A correction: from 18.7 to 19.7 s the reference's speed ranged from
  -0.039 to +0.141 rad/s (the sitting's record above says "within 0.1 rad/s"),
  while the friction term swung from -0.479 to +0.500 Nm. The near-pause
  reading stands.

**His decision for the repeat:** one run at 0.2 Nm with the blend at
0.02 rad/s, the effort limit kept at 1.5 Nm and the speed stop at
2 rad/s. The limit is not lowered: the stalled command (1.24 Nm) already
holds the model and rotor terms besides the cap and the level, lowering
it would change the stalled response too, and the clamp needs no nominal
case to show it. The simulated improvement is a prediction from a plant
fitted to sitting 11; the repeat is its first test on the arm.

**What changed after his reply:**

- `94a100e`: the three exits between the activation and the switch to
  current mode (held-posture read failure, a posture inside the
  soft-limit margin band, the track's clearance against the servo's
  limits) print the same `RUN OVER` line as every other end when the
  verified shutdown succeeded. On an unclean shutdown the guard's
  `SHUTDOWN FAULT` stays the only message. The emulator test asserts
  the line for the servo-limit refusal and reaches the margin-band
  refusal in a new case; the read failure is not reached by a test.
- The repeat's run sheet: a timing probe with any read or write failure
  is kept and repeated before the powered run (his rule, adopted by the
  owner), and the comparison with sitting 11 lists the release posture,
  the arrival, the lead by direction, the RMS error and the excursion
  about 6.5 s into the motion.

**State:** the operator's build rebuilt at `94a100e`, no errors or
warnings. Full suite there 842 of 843. The one failure is
`x7_pd_breakaway_smoke`, in its `bad_gap_stop_escalated` case: the
case's base emulator run had a real failed read while the suite ran in
parallel, so the copy tampered to look like one was accepted. The same
failure was seen once before under load; the test passed alone in the
same build right after, and at `da464d3` in the full suite. The test is
untouched and the cause is open.

### Sitting 12: the repeat at 0.2 Nm (2026-12-04)

One powered run, T2, at 19:23 on the operator's build at `94a100e`: the
command, file, window and speed stop of sitting 11, the friction level at
0.2 Nm. The reviewer had no objection left (his reply to MESSAGE-19).
Two timing probes ran before it, at 18:46 and at 19:22, both with no read
or write failure (1000.03 Hz each). A retyped probe command left one
empty log file (`p1-probe-2.csv`): the tool refused the existing summary
name after it had created the log.

**Outcome:** COMPLETED. `check_float_log.py --pd` accepts the log (exit
0). The loop ran at 1000.03 Hz with no read or write failure and a
largest interval of 1.171 ms. No bound, limiter or stop acted. The owner
released the elbow at a bend of 103.5 degrees, 32.8 degrees from the
first posture (sitting 11: 97.0 and 26.3), with the shoulder lift at
36.7 degrees (sitting 11: 52.2).

| Figure | T1 (0.5 Nm) | T2 (0.2 Nm) | Simulated for 0.2 Nm |
|---|---|---|---|
| Home move: largest error [deg] | 3.6 | 3.5 | 1.8 |
| Arrival error [deg] | +1.05 | -0.97 | -0.16 |
| Tracking error, largest [deg] | 4.86 | 3.29 | 1.97 |
| Tracking error, RMS [deg] | 2.02 | 1.30 | 0.69 |
| Fastest 50 ms mean [rad/s] | 0.83 | 0.77 | 0.63 |
| Elbow, peak 10 ms encoder speed [rad/s] | 1.23 | 0.92 | |
| Feedback, largest [Nm] | 0.80 | 0.58 | 0.32 |
| Feedforward, largest [Nm] | 0.77 | 0.47 | |
| Applied beyond gravity, largest [Nm] | 0.83 | 0.79 | |
| Largest change of the command in one update [Nm] | 0.21 | 0.27 | |
| Residual after the motion [deg] | 0.07 | 0.23 | |

**The comparison the reviewer asked for,** by his method (tracking rows
with the reference faster than 0.1 rad/s, by direction; it reproduces
his figures for T1):

| | T1 | T2 |
|---|---|---|
| Mean error, positive travel [deg] | +2.92 (ahead) | -0.27 (behind) |
| Mean error, negative travel [deg] | -1.48 (ahead) | +1.26 (behind) |
| Mean feedback, positive travel [Nm] | -0.414 | +0.047 |
| Mean feedback, negative travel [Nm] | +0.203 | -0.182 |
| Directional half-difference of the torque beyond gravity, less model and rotor terms [Nm] | 0.191 | 0.314 |
| The same split's offset [Nm] | -0.105 | -0.067 |
| Error from 6.0 to 7.5 s into the motion [deg] | -3.43 to +4.86 | -0.41 to +1.44 |
| Peak 10 ms speed there [rad/s] | 1.23 | 0.15 |
| Error from 10.0 to 11.8 s into the motion [deg] | -2.92 to +3.15 | -3.06 to +3.29 |

- **The to-and-fro at the near-pause is gone,** as simulated: a span of
  1.9 degrees where T1 had 8.3, at 0.15 rad/s where T1 had 1.23.
- **The elbow no longer leads; it now lags a little,** mostly in
  negative travel. The feedback no longer opposes the friction term; it
  adds to it.
- **The two runs do not agree on the level.** The same estimate reads
  0.19 Nm from T1 and 0.31 Nm from T2. The runs differ in the level
  itself, in how the elbow moved (T1 ran ahead in catches), and in the
  upper arm's posture. Two runs do not tell these apart.
- **The largest error moved to the motion's fastest part** (10 to 12 s
  into it, the reference between -0.42 and +0.50 rad/s). Its size is the
  same in both runs (6.1 and 6.3 degrees of span), with the sign
  reversed: ahead in T1, behind in T2.
- **The error is larger than simulated** (3.3 against 2.0 degrees, RMS
  1.3 against 0.7). The simulated plant was fitted to T1's 0.19 Nm.
- **The largest command change,** 0.27 Nm, is again one update with a
  two-count encoder change (against the direction of travel).
- **The shoulder lift moved 2.8 degrees during the motion** and stayed
  there, nearly all of it in the fastest part (1.5 degrees within one
  second). In T1 it moved 0.8 degrees. It only floats. The other joints
  moved 0.9 degrees or less.

The owner saw and heard nothing unusual. He did not notice the upper arm
sinking, nor anything particular in the motion's fastest part.

The sitting is archived as `near1k-s12-20261204/` (seven files and their
`SHA256SUMS`; manifest in `docs/records/data-archive.md`).

**The owner's decision after the run:** the elbow's friction level stays
at 0.2 Nm. The two runs' estimates (0.19 and 0.31 Nm) lie on either side
of it, a higher level brings back the swing at the near-pause, and the
error that remains is in the motion's fastest part, which did not change
with the level.

### x7_pd on every arm joint: first figures and their screens (2026-12-04)

The owner's direction after sitting 12: run the hold, the step and the
tracking run on every arm joint, settle rough figures for each from its
own runs, then go on to all joints following the taught motion together.

**What the taught motion asks of each joint** (model
`models/crane_x7/crane_x7.ztk`; inertia and gravity along the motion with
the other joints on their own columns):

| Joint | `--joint` | Servo | Range [deg] | First frame [deg] | Speed [rad/s] | Acceleration [rad/s^2] | Gravity [Nm] | Link inertia [kg m^2] |
|---|---|---|---|---|---|---|---|---|
| Shoulder pan | `pan` | ID 2 | -17.6 to +102.1 | +96.0 | 0.64 | 3.7 | 0 | 0.038 to 0.059 |
| Shoulder tilt | `tilt` | ID 3 | -26.5 to -7.2 | -16.0 | 0.23 | 2.0 | +1.51 to +2.08 | 0.059 to 0.126 |
| Upper-arm twist | `twist` | ID 4 | -28.8 to +9.7 | -13.9 | 0.47 | 2.7 | within 0.1 | 0.018 to 0.031 |
| Elbow | `elbow` | ID 5 | -115.4 to -48.5 | -70.8 | 0.50 | 5.3 | 0.88 to 1.33 | 0.031 |
| Forearm twist | `forearm` | ID 6 | -10.5 to +13.5 | +3.8 | 0.48 | 5.1 | about 0 | 0.0003 |
| Wrist flex | `flex` | ID 7 | -24.7 to +29.2 | -23.7 | 0.86 | 10.7 | 0.06 | 0.0005 |
| Wrist rotation | `wrist` | ID 8 | 3 degrees in all | -17.8 | 0.10 | | about 0 | under 0.001 |

Every column stays 45 degrees or more inside the model's limits. The
gripper does not move in the recording and is left out.

**The first figures** (`arm_pd::kJoints` in `crane_x7_tuning.hpp`, one
row per joint; `e737a09`):

| Joint | Kp [Nm/rad] | Kd [Nm s/rad] | Feedback cap [Nm] | Friction level [Nm] | Rotor [kg m^2] | Feedforward bound [Nm] | Effort limit [Nm] |
|---|---|---|---|---|---|---|---|
| Shoulder pan | 8 | 0.25 | 1.0 | 0.1 | 0.02 | 1.0 | 1.5 |
| Shoulder tilt | 8 | 0.25 | 1.0 | 0.2 | 0.02 | 1.0 | 1.5 |
| Upper-arm twist | 8 | 0.25 | 1.0 | 0.1 | 0.02 | 1.0 | 1.5 |
| Elbow | 8 | 0.25 | 1.0 | 0.2 | 0.02 | 1.0 | 1.5 |
| Forearm twist | 5 | 0.25 | 0.5 | 0.05 | 0.01 | 0.5 | 1.0 |
| Wrist flex | 5 | 0.25 | 0.5 | 0.05 | 0.01 | 0.5 | 1.0 |
| Wrist rotation | 5 | 0.25 | 0.5 | 0.05 | 0.01 | 0.5 | 1.0 |

- **Where they come from:** the three large joints borrow the elbow's
  candidate A, the three small ones the wrist rotation's top level, which
  ran on the arm on 2026-11-30. They are starting values, not results:
  each joint's own runs replace them.
- **The friction levels are guesses on the low side.** The September
  position-mode log read 0.01 Nm on the pan, 0.75 on the tilt, 0.03 on
  the twist and 0.07 on the wrist flex as directional half-differences;
  the elbow read 0.48 there and 0.19 to 0.31 Nm in its tracking runs.
  The tilt's first value was 0.4 Nm; with little friction in the plant
  it pushed the tilt 7.6 degrees off and reached the cap, so it is 0.2.
- **The tracking procedure is shared:** the home move, the arrival
  check, the loss watch and the speed stop are the elbow's on every
  joint. So are the step's delay and its rest check; its size is per
  joint (below).

**The app, the checker and the tools.** `x7_pd --joint` takes the seven
names above. Each joint has candidate A (`--level A`) as a hold, with
`--step` or with `--track`; the five new joints have nothing else (no
ladder, no `--move`, no probe), and candidate A runs on the reply-paced
loop only. The elbow's and the wrist rotation's existing runs are
unchanged. `check_float_log.py --pd` reads any joint's log against the
same table and refuses a log that carries another joint's figures
(`947d0d7`); all 86 logs of the earlier sittings keep their verdicts and
messages. `pd_track.py` and `pd_phases.py` name the joint. `pd_hold.py`
keeps scoring the elbow and the wrist rotation, `pd_step.py` the elbow
alone; on the other joints they print the measures and say that no pass
figures are set. A new emulator test (`x7_pd_joints_smoke`) runs a hold, a step
and a small recorded motion on each of the six joints.

**Rigid simulation: each joint alone on its taught column.** 72 runs per
joint: breakaway friction 0.02, 0.2, 0.5 and 1.0 Nm, sliding at half or
all of it, three rotor inertias, released 5 degrees ahead and 20 degrees
to either side of the first frame. Largest figures over the completed
runs:

| Joint | Completed up to 0.5 Nm | Tracking error [deg] | RMS [deg] | Fastest 50 ms mean [rad/s] | Feedback [Nm] | At 1.0 Nm |
|---|---|---|---|---|---|---|
| Shoulder pan | 54 of 54 | 4.5 | 2.5 | 0.69 | 0.69 | 6 of 18 |
| Shoulder tilt | 54 of 54 | 3.7 | 2.0 | 0.42 | 0.59 | 6 of 18 |
| Upper-arm twist | 54 of 54 | 3.8 | 2.5 | 0.60 | 0.57 | 6 of 18 |
| Forearm twist | 42 of 54 | 5.1 | 2.7 | 0.81 | 0.50 (cap) | 0 of 18 |
| Wrist flex | 42 of 54 | 5.7 | 2.7 | 1.35 | 0.50 (cap) | 0 of 18 |
| Wrist rotation | 42 of 54 | 5.1 | 2.6 | 0.72 | 0.50 (cap) | 0 of 18 |

- A run that does not complete ends `NOT ARRIVED`: the home move stops
  short and the joint holds there, powered. On the small joints that
  starts at 0.5 Nm of breakaway friction, where the cap and the level
  together (0.55 Nm) barely exceed it.
- **The wrist flex is the fast one:** its column asks 0.86 rad/s and
  10.7 rad/s^2, and with next to no friction the joint reaches a 50 ms
  mean of 1.35 rad/s with the feedback at its cap. The speed stop for
  these runs is 2 rad/s.
- With next to no friction (0.02 Nm) every joint completes all its runs.
- **What this simulation does not show:** the floating joints never move
  in it, because their assumed friction holds them. On the arm the
  shoulder tilt sank 2.8 degrees while the elbow moved (sitting 12).
- **The shoulder tilt is lightly damped at these gains** if its friction
  is small: a damping ratio of about 0.1 on its inertia without
  friction. Its step on the arm is the first look at that.

**Flexible joint, no friction at all: the hold.** The elbow's screen
repeated on every joint (hidden case `[arm_pd_flex]`): a two-mass joint
without dry friction or gravity, the encoder in whole counts, one or three
cycles of dead time, the gear deflected by 0.05 rad at the start. Three
transmissions: a 13 Hz and a 4.5 Hz mode planted at the joint's own
inertia whatever stiffness that takes, and the stiffness that the elbow's
13 Hz case implies (81 Nm/rad) carried to the joint. Rotor 0.005, 0.02
and 0.05 kg m^2. "Decays" means the joint comes to rest within two counts.

| Joint | 13 Hz planted | 4.5 Hz planted | 81 Nm/rad (mode on this joint) |
|---|---|---|---|
| Shoulder pan | decays | grows; the motion stop ends it | decays (9 to 22 Hz) |
| Shoulder tilt | decays | grows at the low inertia and the motion stop ends it; at the high one a swing of 1 to 3 degrees stays, below the stop | decays (8 to 21 Hz) |
| Upper-arm twist | decays, except the lightest corner (0.018 and 0.005 kg m^2): sustained at the cap until the motion stop | grows; the motion stop ends it | decays (10 to 23 Hz) |
| Elbow | decays | grows; the motion stop ends it | decays (10 to 22 Hz) |
| Forearm twist | sustained at the cap with rotor 0.005 and 0.02 until the motion stop; decays with 0.05 | grows; the motion stop ends it | decays, or one count at about 0.1 Nm with rotor 0.005 (83 to 85 Hz) |
| Wrist flex | the same | the same | the same (64 to 67 Hz) |
| Wrist rotation | the same | the same | the same (102 to 103 Hz) |

- **The pattern is the elbow's:** the damping gain is safe below
  2 zeta omega (J_m + J_l). At 0.25 Nm s/rad the 13 Hz mode clears that
  on the large joints and not on a small joint with a light rotor; the
  4.5 Hz mode clears it nowhere except on the tilt at its largest
  inertia. Where it grows, the speed stop ends the run with the link
  within 3 to 7 degrees of where it started.
- **A 13 Hz mode on a small joint needs a very soft transmission**
  (about 2 Nm/rad on 0.0003 kg m^2). With the elbow's stiffness the mode
  sits at 64 to 103 Hz and decays. The wrist rotation held on the arm at
  these very gains (2026-11-30: no oscillation, returns in 0.3 to 0.4 s
  without overshoot). The forearm twist and the wrist flex have not run.
- This screen has no dry friction, so it is the case of a joint with next
  to none. It says nothing about a step or a motion.

**The plan on the arm.** One joint per sitting or several, as the owner
decides, in this order: wrist rotation, wrist flex, forearm twist,
upper-arm twist, shoulder pan, shoulder tilt. Per joint: a plain hold, a
step in each direction, then the joint alone on its taught column with
the others floating. Its friction level is then read from its own
tracking run, as on the elbow. All seven together come after that.

### The reference step on every joint: 5 degrees on the three small ones (2026-12-04)

The step had not been simulated off the elbow. A hidden case
(`[joint_step]` in `joint_track_sim_test.cpp`) runs candidate A's step on
each joint of the rigid arm standing on the taught motion's first frame:
breakaway friction 0.02, 0.07, 0.2 and 0.5 Nm, sliding at half or all of
it, rotor 0.005, 0.02 and 0.05 kg m^2, both directions (48 runs per
joint). The app's motion stop (2 rad/s averaged over 50 ms) only observes.

**With 10 degrees everywhere:**

| Joint | Fastest 50 ms mean [rad/s] | Overshoot [deg] | At rest within [s] | Ends short by up to [deg] | Motion stop would fire |
|---|---|---|---|---|---|
| Shoulder pan | 1.50 | 6.4 | 2.3 | 3.0 | never |
| Shoulder tilt | 1.20 | 6.9 | 3.8 | 3.5 | never |
| Upper-arm twist | 1.90 | 5.9 | 2.0 | 3.1 | never |
| Elbow | 1.87 | 6.0 | 2.1 | 3.2 | never |
| Forearm twist | 2.18 | 4.2 | 1.2 | 2.8 | 6 of 48 |
| Wrist flex | 2.18 | 4.2 | 1.2 | 2.8 | 6 of 48 |
| Wrist rotation | 2.18 | 4.2 | 1.2 | 2.8 | 8 of 48 |

- **On a small joint the 10 degree step is sized at the motion stop.**
  The feedback's 0.5 Nm on a rotor of 0.005 kg m^2 with next to no link
  gives 2.0 to 2.2 rad/s over 50 ms when friction is 0.07 Nm or less. All
  20 stops are in that corner; with a rotor of 0.02 the step peaks at
  1.6 rad/s.
- The large joints stay under the stop. The upper-arm twist comes closest
  (1.90 rad/s with the lightest rotor and next to no friction), as the
  elbow does in the same corner (1.87).
- The tilt takes longest to settle (3.8 s with next to no friction): its
  light damping at these gains, as noted above.

**The step's size is now per joint** (`step_rad` in `arm_pd::kJoints`):
10 degrees on the pan, the tilt, the twist and the elbow, 5 degrees on
the forearm twist, the wrist flex and the wrist rotation. The room a step
needs follows it (the step plus 10 degrees: 20, or 15 on the small
joints). The checker reads each log against its joint's size and refuses
a small joint's log that declares 10 degrees.

**With 5 degrees on the small joints** (the same 48 runs each):

| Joint | Fastest 50 ms mean [rad/s] | Overshoot [deg] | At rest within [s] | Ends short by up to [deg] | Does not start |
|---|---|---|---|---|---|
| Forearm twist | 1.10 | 2.1 | 0.8 | 2.3 | 12 of 48 |
| Wrist flex | 1.10 | 2.1 | 0.9 | 2.2 | 12 of 48 |
| Wrist rotation | 1.10 | 2.1 | 0.9 | 2.3 | 12 of 48 |

- The stop never fires. The request is Kp times 5 degrees, 0.44 Nm, under
  the 0.5 Nm cap, so the response is the linear one.
- **A joint with 0.5 Nm of breakaway friction does not start** (all 12
  such runs): 0.44 Nm does not break it loose. With 10 degrees 3 of those
  12 started. The September log read 0.07 Nm on the wrist flex and none
  on the forearm twist.
- `pd_step.py` no longer scores the wrist rotation: its figures were
  chosen for the elbow's 10 degree step. No wrist step log existed.

### The step and the taught track on a flexible joint, and the trace between two runs (2026-12-05)

**The reviewer's reading of the plan for the three small joints.** He
approved the first run alone (the wrist rotation's hold) and would have
ended the sitting there to read its log. His reason: on the two-mass
fixture, without friction, the 5 degree step can leave a small joint
swinging at its cap while the motion stop never fires. His worst case:
the wrist flex with a 13 Hz mode, a rotor of 0.020 kg m^2 and one cycle
of delay swings 4.83 degrees peak to peak in the last second, its
feedback capped on 615 updates of that second, with a peak link speed of
3.32 rad/s. With 81 Nm/rad the same joint rests within 0.01 degrees. The
stop measures the net displacement over 50 ms, so a joint that reverses
within the window passes under it. He asked for a starting gain that
decays in the flexible cases or evidence that narrows the stiffness, for
the step and the taught track (with its feedforward) to be screened, and
for the trace of each run to decide the next. He also read sitting 12:
it supports keeping the elbow's friction level at 0.2 Nm; two runs do
not establish that the error in the fast part is independent of
friction.

**His figures reproduce exactly.** Two hidden cases extend them:
`[arm_flex_step]` in `joint_pd_elbow_sim_test.cpp` (the reference step
on the two-mass joint, each joint at candidate A with its own step) and
`[joint_flex_track]` in `joint_track_sim_test.cpp` (the joint alone on
its column of the taught motion, with the table's feedforward). Both run
rotors of 0.005, 0.01, 0.02 and 0.05 kg m^2, one and three cycles of
delay, a mode damping of 0.05 and no friction, over a ladder of
transmission stiffness.

**The step: where the joint keeps swinging at its cap** (capped updates
in the last second, the worse of both delays):

| Joint (step, gains, cap) | Rotor 0.005 | Rotor 0.01 | Rotor 0.02 | Rotor 0.05 |
|---|---|---|---|---|
| Forearm twist (5 degrees, 5 and 0.25, 0.5 Nm) | 15 Nm/rad and softer | 5 and softer | 3 and softer | never |
| Wrist flex (the same) | 20 and softer | 10 and softer | 5 and softer | never |
| Wrist rotation (the same) | 10 and softer | 5 and softer | 1.5 and softer | never |
| Elbow (10 degrees, 8 and 0.25, 1.0 Nm) | 15 and softer | 20 and softer | 20 and softer | 15 and softer |

- **It takes a soft transmission and a light rotor together.** From
  30 Nm/rad on every small-joint run rests (within 0.5 s up to a rotor
  of 0.02, within 1.4 s at 0.05) with no capped update in the last
  second and at most 1.3 rad/s over 50 ms.
- **Every run that keeps swinging does so at the cap:** 346 capped
  updates or more in the last second and 1.8 degrees or more peak to
  peak. No small-joint run swings on below the cap.
- The motion stop fires in the softest cases alone (5 Nm/rad and
  softer).

**The taught track with its feedforward has the same boundary.** The
joint keeps swinging at the cap after the motion with 10 to 20 Nm/rad
and softer at a rotor of 0.005, with 3 to 10 at 0.01, with 1.3 to 3.2 at
0.02, never at 0.05. From 30 Nm/rad on every run completes with no
capped update in the last second. The error stays within 1.6 degrees up
to a rotor of 0.02; at 0.05 within 2.4 degrees on the forearm twist and
4.9 degrees on the wrist flex (24 to 29 capped updates in its fast part,
1.41 rad/s over 50 ms).

**No other gain set rests over the whole range.** Ten other sets were
tried on the step (Kd 0.15, 0.10, 0.05 and 0.03 with Kp 5, 3 and 2; the
cap halved), 90 runs each on a shorter ladder. A selection:

| Kp, Kd, cap | Still capped in the last second | Swinging on below the cap |
|---|---|---|
| 5, 0.25, 0.5 (candidate A) | 26 | 1 |
| 5, 0.15, 0.5 | 14 | 1 |
| 5, 0.10, 0.5 | 12 | 31 |
| 5, 0.05, 0.5 | 4 | 59 |
| 5, 0.03, 0.5 | 0 | 61 |
| 3, 0.10, 0.5 | 12 | 31 |
| 2, 0.03, 0.5 | 0 | 60 |
| 5, 0.25, 0.25 | 26 | 0 |

Less damping takes the soft cases off the cap and leaves the stiff ones
ringing on (without friction the rigid mode is under-damped). Halving
the cap halves the swing and changes nothing else.

**What narrows the range is the elbow.** The elbow and the three small
joints carry the same servo model (XM430-W350; `config/crane_x7.toml`).
In the same model the elbow's own step keeps swinging up to 15 or
20 Nm/rad at every rotor, with the motion stop firing, and is marginal
at 30. On the arm (sitting 10) both of its steps rested after one swing
within 0.23 s, with the cap acting on 50 and 40 rows right after the
step. Within this model the servo's rotor and stiffness therefore lie
outside the set in which a small joint keeps swinging. The model has no
friction, and the elbow has more of it (0.2 to 0.5 Nm) than the small
joints: the argument narrows the range and does not close it.

**The wrist rotation has run at exactly these gains** (2026-11-30, 5 and
0.25, cap 0.5 Nm): holds within one count, no capped row, at most
0.34 Nm under twists by hand, quiet within a second after them and after
a programmed move of 17 degrees.

**The owner's decision:** the twelve runs of the confirmed sheet stay,
with the log of each run checked before the next, and the sitting stops
if a check or the arm shows something unfavourable.

**The check is `tools/pd_osc.py`:** per window of one second from the
release marker, the swing of the joint's error in counts, its reversals
(the error turns back by 3 counts or more), the feedback torque and the
capped rows. It raises a flag, fixed before the runs, when

- a quiet window (hands off, nothing asked of the joint) has a capped
  row, two or more reversals, or a mean error beyond 2 degrees;
- the first second after a step has 6 or more reversals or more than 200
  capped rows;
- a window of a moving track has 12 or more reversals or more than 500
  capped rows;
- an arm joint reached 80 percent of the stop's speed, the motion stop
  ended the run, the step was not taken, or the track did not reach the
  hold after its motion.

In the model every run that keeps swinging raises the first flag by a
wide margin (346 capped rows or more where one is enough). On the archived logs
the elbow's step and hold raise none. The elbow's two accepted track
runs move in catches, up to 6 reversals in a second; the count asked of
a moving track was first 6, flagged one of them, and was set to 12
before any small-joint run. A slower swing that exists only while the
track moves and stays below the cap is not flagged: the table shows it
and the reader decides.

### The reviewer's reading of the check and of the stiffness argument (2026-12-05)

**His reading.** The first run (the wrist rotation's hold) can proceed,
and the decisions between two runs are the owner's and the developer's.
The check catches the sustained swing of his earlier review: a synthetic
13 Hz step response raises four flags, and the archived elbow step and
track raise none. He would keep the thresholds. Two findings concern
which rows the tool examined:

1. **A run passed without a quiet second after its motion.** A completed
   track whose log ended 0.2 s after `motion over`, and a step whose log
   ended 0.25 s after the step, gave `no flag`: a quiet window before
   the motion satisfied the coverage check.
2. **A fast burst across two windows passed.** A half-second 13 Hz burst
   of 4.4 degrees peak to peak laid across a boundary counted 7
   reversals in each window, under the 12 asked of a moving track.

He also asked that a track which ended on a bad sample in its last state
count as incomplete, as `pd_track.py` reports it, and that the torque
column be labelled as what it is: the RMS about the window's own mean, a
ripple, which reads zero for a constant holding torque.

**On the stiffness:** 30 Nm/rad is a result of the sampled frictionless
model and not a measured lower bound for the three joints. The elbow's
quick settling is consistent with a stiffer transmission, and friction
can give the same observation with a softer one. The flexible track
screen starts exactly on the first frame with the model's masses scaled
to next to nothing: it exercises the playback with the rotor and
friction feedforward and leaves the home excursion and the link-inertia
feedforward largely untested. The stronger evidence for the wrist
rotation is its own history at these gains (no capped row in the hold
and in the programmed move, 0.165 Nm of feedback at most in the move).
He supports the wrist rotation's step as the next single trial after a
quiet hold, and would keep a separate decision before the first moving
command of the wrist flex and of the forearm twist: a check after a run
can prevent repeating an unfavourable response and cannot interrupt its
first occurrence. He would not give one approval for all twelve runs.

**The tool as changed.** The table for the reader is unchanged except
for the column's label. The flags are now judged on the rows themselves:

- **Stretches in place of table windows.** Quiet stretches (as before:
  hands off, nothing asked), the 2 s from the step row, and a track's
  home, rest and motion with the first second after the motion. No row
  of a stretch is left out, the last piece the table drops included.
- **Rolling windows.** Within a stretch every count is taken over one
  second, one window every 0.1 s and a last one flush with the end. A
  burst across a table boundary counts whole: his burst gives 13.
- **A quiet second after the motion is required.** A taken step without
  a full quiet second after it (so a log shorter than 3 s after the
  step) and a completed track without one after its motion (shorter
  than 2 s after it) raise `no-quiet-window`.
- **`track-incomplete`** also on a bad sample.

The archived elbow step, hold and track logs still raise no flag (at
most 6 reversals in any rolling second of the two track runs). The wrist
rotation's hold of 2026-11-30 with twists by hand now raises
`swinging-at-rest`, as a hand in a quiet stretch should.

**The owner's decision:** the twelve runs stay in one sitting, with one
change. Before the first moving command of the wrist flex and of the
forearm twist the sitting pauses: he is given what the wrist rotation's
block showed and that joint's hold trace, and gives an explicit go or
stop. In run 4 the operator waits five seconds after `motion over`
before ending the run, so that the log holds its quiet seconds.

**Two narrower corrections from his next reading (the same day).** He
confirmed the two fixes, replayed the archived elbow steps and track
runs (all clear) and supports starting the sitting, one run at a time,
with the owner's two pauses as the separate decision he meant. He found
that "any one second" overstated the rule: with windows sampled every
0.1 s, 510 capped rows within one second can show as 460 in the best
sampled window and stay under the 500. He also found that the last
sampled window of a stretch of exactly one second started one row
before the stretch. Now the capped rows are counted in the window from
every row of a stretch, which is any one second; the reversals and the
mean error stay on windows sampled every 0.1 s and are described so;
and no window reaches outside its stretch.

### Sitting 13: the three small joints, a hold, a step each way and the taught motion (2026-12-07)

Thirteen powered runs between 10:21 and 11:06 on the operator's build of
`931447a` (the app's sources are unchanged up to the head `bf4fffb`),
after one timing probe with no read or write failure (1000.01 Hz, one
overrun). Every run: `check_float_log.py --pd` exit 0, no read or write
failure, largest feedback interval 1.06 to 1.25 ms, no capped update,
no limiter row. No joint kept swinging after a step.

**How the sitting went, against the sheet.**

- The first hold (`w1-hold.csv`) was ended by the motion stop: the
  floating forearm twist turned 30 degrees (below). It was repeated as
  `w1-hold-2.csv`.
- The two steps and the track of the wrist rotation (W2, W3, W4) were
  run back to back, without the check between them that the sheet asks
  for: W3 and W4 started before the log before them had been read. The
  three logs were checked together afterwards and raised no flag. That
  is a check in retrospect, not a decision taken at the arm. From F1 on
  every run was checked before the next.
- The two pauses were held, by the owner's account (no log records
  them): after F1 and after R1 he was given the earlier runs' findings
  and that joint's hold trace, and started F2 and R2 himself.
- F4 completed its motion and then ended on its 35 s window, not on a
  second ENTER (`operator_end=0`). The other eleven completed runs were
  ended by the operator.

**The steps** (5 degrees, 8 s after the release marker, Kp 5, Kd 0.25,
cap 0.5 Nm):

| Run | 90 percent [s] | Overshoot [deg] | At rest, from the reference [deg] | Feedback, largest [Nm] | Fastest 50 ms mean [rad/s] | Reversals in the 2 s after the step |
|---|---|---|---|---|---|---|
| Wrist rotation, positive (`w2-step-pos.csv`) | 0.17 | none | 0.08 short | 0.49 | 0.96 | 0 |
| Wrist rotation, negative (`w3-step-neg.csv`) | 0.19 | none | 0.09 short | 0.44 | 0.98 | 0 |
| Wrist flex, positive (`f2-step-pos.csv`) | not reached | none | 0.87 short | 0.44 | 0.86 | 0 |
| Wrist flex, negative (`f3-step-neg.csv`) | not reached | none | 0.60 short | 0.43 | 0.77 | 0 |
| Forearm twist, positive (`r2-step-pos.csv`) | 0.12 | 0.19 | 0.02 | 0.44 | 1.17 | 0 |
| Forearm twist, negative (`r3-step-neg.csv`) | 0.18 | none | 0.17 short | 0.45 | 0.98 | 0 |

The wrist flex moves 4.1 to 4.4 degrees (4.13 and 4.39) and stops
there, with the feedback at 0.05 to 0.08 Nm: its friction holds it, and
the controller has no integral term. The sustained swinging at the cap
of the flexible model appeared on none of the three joints. That does
not measure a stiffness; it says that the sampled soft cases are not
this arm's.

**The taught motion:**

| Figure | Wrist rotation (`w4-track.csv`) | Wrist flex (`f4-track.csv`) | Forearm twist (`r4-track.csv`) |
|---|---|---|---|
| Home move [deg] | 16.1 | 24.5 | 0.4 |
| Home move: largest error [deg] | 0.48 | 0.40 | 0.38 |
| Tracking error, largest [deg] | 0.40 | 1.29 | 0.80 |
| Tracking error, RMS [deg] | 0.10 | 0.53 | 0.34 |
| Most reversals in a sampled second while moving | 3 | 5 | 6 |
| Feedback, largest [Nm] | 0.22 | 0.20 | 0.21 |
| Fastest 50 ms mean of the joint [rad/s] | 0.30 | 0.80 | 0.46 |
| Residual after the motion [deg] | +0.05 | -0.70 | 0.00 |

**The friction estimates** (tracking rows with the reference faster
than 0.05 to 0.2 rad/s, by direction: the half-difference of the torque
beyond gravity less the model and rotor terms, as for the elbow):

| Joint | Half-difference [Nm] | Offset [Nm] | Feedforward level used [Nm] |
|---|---|---|---|
| Wrist flex | 0.073 to 0.084 | +0.012 to +0.020 | 0.05 |
| Forearm twist | 0.016 to 0.029 | -0.016 to -0.024 | 0.05 |
| Wrist rotation | no estimate | | 0.05 |

- The wrist rotation's motion travels almost only one way. Its home
  move, in the negative direction, took 0.044 to 0.053 Nm.
- The forearm twist is lopsided: next to no torque in positive travel
  and 0.03 to 0.05 Nm in negative travel, and in positive travel the
  joint ran 0.5 degrees ahead of its reference. The level of 0.05 Nm is
  too high for it.
- F4 ran for the most part with the forearm rolled a quarter turn
  (below), where gravity loads the flex least. Its figure is the flex's
  friction; the run is not the taught motion in the taught plane.

The feedforward levels are unchanged. Setting them from these figures
is a change to the controller's table and goes to the reviewer.

**Why the floating forearm twist rolls.** The question was open since
2026-12-01. In `w1-hold.csv` the joint stood still to the count for 9 s
after the marker with a gravity command of 2.5 mNm, which rounds to no
current. The floating upper-arm twist crept and then slid 4.4 degrees to
its zero; that raised the forearm twist's command to 3.0 mNm, and at
11.869 s its goal current went from 0 to 1 count. The joint was two
counts away 54 ms later and rolled at 4 to 5 degrees per second, the
command growing with the roll, until the 30-degree stop.

Over the sittings' logs through the end of sitting 13 in which the
forearm twist floats (its own four PD runs left out), in stretches of
0.5 s or more at one value of its goal current:

| Goal current | Stretches | Seconds | Rolling faster than 1 degree per second |
|---|---|---|---|
| 0 counts | 43 | 900 | 5 |
| +1 count | 33 | 58 | 30 (median +4.75 degrees per second) |

- This table first stood as a snapshot taken during the sitting, through
  `w1-hold.csv` (31 stretches and 740 s at zero counts with 4 rolling,
  29 and 53 s at one count with 28 rolling); the reviewer found that.
  With the forearm twist's own PD runs counted too, the zero-count row
  is 52 stretches and 934 s; the one-count row does not change.
- It shows that a one-count command and a roll go together. It does not
  measure a breakaway friction.

- The floating wrist flex and upper-arm twist stay put at one to three
  counts; the floating wrist rotation never left zero counts. It is
  this servo (ID 6).
- One count is about 5 mNm. In F4 the joint also turned at -1 and -2
  counts, and coasted for 3 s at zero counts until the hand hung in
  balance. Under the PD it once stood one count off its reference
  against one count of current (R1). So its friction is of the order of
  a count of current: far less than the wrist flex's.
- What inside the servo sets the steady speed is not known.
- The model's gravity torque, computed offline for a logged posture,
  reproduces the logged commands on the upper-arm twist, the forearm
  twist and the wrist flex to the log's resolution (0.1 mNm). With it
  the forearm twist's
  command was predicted for each run of the wrist flex: under one count
  for the two steps, and for the track only if the forearm is released
  within about 2 degrees of zero twist.
- In F4 it was released at +6.5 degrees. Its command reached one count
  as the hand bent in the home move; it rolled to +81 degrees, at up to
  1.14 rad/s over 50 ms, stood there for the first 11 s of the motion,
  and rolled back to -2.5 degrees as the hand swung to the other side.
  It passed 30 degrees from its release reading 6.12 s after the
  marker, in the home move, 1.09 s before the motion started, and was
  74.6 degrees away at the most.
  The speed stop (2 rad/s) did not fire and `pd_osc.py` raised no flag:
  it warns from 1.6 rad/s and does not look at how far another joint
  travels.

This matters for a run in which this joint floats. With every joint
under the PD, as in the all-joint run, nothing floats.

**The step's rest rule on the forearm twist.** A step is taken only if
the joint stayed within a band of 1.5 counts of its anchor for the half
second before it. In R1 the forearm twist stood one count off and
flickered to two about three times a second: 46 of 429 half-second
windows would have passed. In R2 and R3 it stood within the band and
both steps were taken at the first try. The rule is unchanged.

**Open after the sitting.**

- The feedforward levels of the wrist flex and of the forearm twist
  against their estimates (above).
- The floating forearm twist: not commanding its single count, or
  holding it, is a controller change; neither is made.
- `pd_osc.py` says nothing about another joint's travel in a track run.
- The full suite has not been run since `931447a`.

The owner closed the sitting. It is archived as `near1k-s13-20261207/`
(sixteen files and their inventory); the manifest in
`docs/records/data-archive.md` carries every checksum.

### The three large joints before their sitting: two screens, and a 5 degree step on the pan and the twist (2026-12-07)

The shoulder pan, the shoulder tilt and the upper-arm twist come next,
under sitting 13's pattern: a hold, a step each way and the joint's own
taught column, each joint alone while the other six float. Their figures
are candidate A's first ones (Kp 8 Nm/rad, Kd 0.25 Nm s/rad, the
feedback capped at 1.0 Nm); none has run on the arm under this
controller. Two screens were run for them first. Both are simulations.

**The flexible joint without friction** (the small joints' screen,
`[arm_flex_step]` and `[joint_flex_track]`): each joint alone as a
two-mass joint, rotor 0.005 to 0.05 kg m^2, one or three cycles of dead
time, a 13 Hz mode planted or a transmission of 1.5 to 81 Nm/rad. The
step is 10 degrees (80 cases per joint), the track the joint's taught
column (48 cases).

| Joint | Step: 13 Hz or 30 Nm/rad and stiffer | Step: softer | Track: 13 Hz or 30 Nm/rad and stiffer | Track: softer |
|---|---|---|---|---|
| Shoulder pan | 32 of 32 quiet; up to 1.92 rad/s over 50 ms, overshoot up to 6.8 degrees | speed stop in 44 of 48 | 24 of 24 completed; error up to 2.9 degrees, RMS 0.95 | speed stop in 21 of 24 |
| Shoulder tilt | 32 of 32 quiet; up to 1.62 rad/s, overshoot up to 7.1 degrees, at rest within 3.8 s | speed stop in 33 of 48 | 24 of 24 completed; error up to 3.7 degrees, RMS 1.37 | speed stop in 14 of 24 |
| Upper-arm twist | speed stop in 18 of 32: all 16 with a rotor of 0.005 or 0.01, 2 of 8 with 0.02 | speed stop in 46 of 48 | speed stop in 9 of 24 (rotor 0.02 and lighter) | speed stop in 23 of 24 |

- "Quiet" is no stop and less than 1 degree of swing in the last second.
- The pan and the tilt behave as the elbow did in this screen: the stiff
  cases decay, the soft ones swing at the cap until the stop.
- **The twist is the light one.** Its link inertia (0.018 kg m^2 at the
  smaller end) is under the elbow's (0.031). With a light rotor the 10
  degree step reaches 2 rad/s at every stiffness, and the stiff cases
  between about 9 and 14 Hz keep swinging at the cap, as on the small
  joints. The arm's small joints showed no such swinging in sitting 13.
- With a 5 degree step on the twist 23 of the 32 stiffer cases are
  quiet (up to 1.26 rad/s); the other nine keep swinging, six of them
  up to the stop.
- With a 5 degree step on the pan all 32 stiffer cases stay quiet (up to
  1.11 rad/s).

**The rigid arm with loose neighbours.** In the earlier rigid screens
the floating joints never moved: they carried 0.6 to 1.5 Nm of friction
and a rotor of 0.05 kg m^2. Sitting 13 read far less on the arm's small
joints (0.02 to 0.08 Nm), September's log 0.01 Nm on the pan and 0.03 on
the twist, and a rigid fit of sitting 13's six steps reads 0.006 to
0.008 kg m^2 for the rotor (rough: inertia, friction and delay fitted
over 0.4 s). A scratch copy of the screen gives the floating joints
those figures (breakaway 0.05 Nm on the pan, 0.3 on the tilt, 0.04 on
the twist, 0.3 on the elbow, 0.03, 0.1 and 0.06 on the three small
joints; rotor 0.0075) and prints every joint's travel. The stepped
joint: friction 0.03, 0.1 and 0.3 Nm, rotor 0.0075 and 0.02, both
directions (12 runs per joint and size), the arm on the taught motion's
first frame.

| Step | Fastest 50 ms mean [rad/s] | Overshoot [deg] | At rest within [s] | The neighbour | Motion stop |
|---|---|---|---|---|---|
| Pan, 10 degrees | 1.41 to 1.87 | up to 3.1 | 0.6 | the floating twist thrown 7.8 to 9.4 degrees, at up to 1.69 rad/s | none |
| Pan, 5 degrees | 0.58 to 0.92 | up to 1.4 | 0.6 | the twist 2.9 to 4.3 degrees, up to 0.83 rad/s | none |
| Tilt, 10 degrees | 0.98 to 1.17 | 3.9 to 6.3 | 0.7 to 2.5 | twist and elbow about 1 degree | none |
| Tilt, 5 degrees | 0.43 to 0.61 | up to 3.2 | 0.3 to 1.9 | under 0.3 degrees | none |
| Twist, 10 degrees | 1.72 to 2.49 | up to 3.5 | 0.5 | the floating pan recoils 5.8 to 7.4 degrees, at up to 1.50 rad/s | 8 of 12 |
| Twist, 5 degrees | 0.74 to 1.23 | up to 1.6 | 0.3 | the pan 2.3 to 3.4 degrees, up to 0.74 rad/s | none |

- **The pan's and the twist's axes are close to parallel** on the taught
  posture (the upper arm stands 16 degrees from the vertical). When one
  of the two is stepped, the other, floating, gives way: the forearm
  stays behind when the pan turns, and the pan recoils when the twist
  turns. The stepped joint then sees less inertia than the rigid screen
  gave it, and is faster: the twist's 10 degree step read 1.90 rad/s
  there with the pan held by 1.5 Nm of friction.
- The tilt hardly moves its neighbours. Its step overshoots most and
  takes longest to rest: the light damping noted before.

The taught column in the same arm (8 runs per joint: four of those
plants, released 5 degrees to one side of the first frame and 30 to the
other):

| Joint | Completed | Tracking error [deg] | RMS [deg] | Fastest 50 ms mean [rad/s] | Feedback [Nm] | The neighbour |
|---|---|---|---|---|---|---|
| Shoulder pan | 8 of 8 | 1.6 | 0.83 | 0.67 | 0.29 | the twist up to 2.5 degrees |
| Shoulder tilt | 8 of 8 | 2.9 | 1.21 | 0.39 | 0.49 | under 0.1 degrees |
| Upper-arm twist | 8 of 8 | 1.3 | 0.87 | 0.48 | 0.24 | the pan up to 3.3 degrees |

**The step is now 5 degrees on the pan and on the twist** (`step_rad` in
`arm_pd::kJoints`); the tilt and the elbow keep 10. The reasons are the
small joints' of 2026-12-04: a 10 degree step of the twist is sized at
the motion stop, and the pan's comes within 0.13 rad/s of it while it
throws the floating twist at 1.7 rad/s, where the stop watches every arm
joint. With 5 degrees the request is 0.70 Nm, under the 1.0 Nm cap, so
both answer as a linear loop. The room a step needs follows (15 degrees
on these two). The checker's table, the unit test of the table and the
emulator test of the six joints follow the change; no step log of either
joint exists.

**What the screens do not show.**

- The floating forearm twist's roll at one count of current (sitting
  13): it floats in all of these runs.
- The floating tilt's sinking (2.8 degrees while the elbow moved in
  sitting 12): in the pan's and the twist's runs it carries the arm on
  the gravity term alone.
- The flexible screen has no friction and the loose one no elasticity.

**Tests with the change** (the development build; `build/` stays the
build of `931447a`, with 10 degree steps on all three, until it is
rebuilt for the sitting): the full suite 846 of 847. The one failure is
an emulator test of another program (`x7_float_log_smoke`: a feedback
interval too long while the suite ran in parallel); it passed alone
right after. `ruff` is clean and strict `mkdocs` passes.

### The reviewer's reading of sitting 13, a flag for another joint's travel, and the owner's rule for it (2026-12-07)

The reviewer verified the sixteen checksums, reran the checker and
`pd_osc.py` on the thirteen powered logs and recomputed the step and
track figures. His reading: the sitting supports its main result (six
steps settled without sustained swinging or a capped feedback, three
taught motions completed), and the largest uncontrolled movement was the
floating forearm twist's.

**Three corrections, made in the sitting's section above.**

- The table of the forearm twist's goal current was a snapshot through
  the first hold. It now runs through the end of the sitting and counts
  only logs in which the joint floats. It shows an association, not a
  breakaway friction.
- The wrist flex's steps moved 4.13 and 4.39 degrees (the text said 4.0
  to 4.2; the table's residuals were right).
- What was checked in retrospect is told apart from what was decided at
  the arm: W3 and W4 started before the log before them was read, the
  two pauses are the owner's account, and F4 ended on its window.

**His decisions on the three proposals.**

1. **Friction levels: supported as candidates, for screening.** At the
   elbow's threshold (0.1 rad/s) he reads 0.079 Nm on the wrist flex and
   0.0195 Nm on the forearm twist; 0.08 and 0.02 Nm are reasonable. The
   wrist flex's figure comes from one posture: most of its rows have the
   forearm rolled about 81 degrees, so it is an effective setting for
   that motion. The wrist rotation stays at 0.05 Nm. The per-joint
   tracking screens are rerun before hardware. **Not made yet:** these
   joints float in the large joints' sitting; the change and its screens
   come before the all-joint run.
2. **A flag for another joint's travel: supported, and made.**
   `pd_osc.py` raises `passive-travel` when an arm joint other than the
   PD joint is more than 30 degrees from its reading on the marker's
   row, on any row from the marker to the log's last, the row that
   tripped a motion stop included. It reports the joint, the direction,
   the largest displacement, and the time and the span of the first row
   beyond. Every report now lists each other joint's largest travel.
   On the archived originals: `w1-hold.csv` (+30.1 degrees, first beyond
   at 15.21 s after the marker, with `motion-stop`) and `f4-track.csv`
   (+74.6 degrees, first beyond 6.12 s after the marker, in the home
   move); no other log of sittings 10 to 13 changes its flags. The
   regressions are his two cases: a tripping row that is the only one
   beyond 30 degrees, and a travel that passes 30 degrees in the home
   move and comes back.
3. **The floating forearm twist: no controller change now, but a
   response during the run before the next sitting.** A flag after the
   run cannot interrupt a roll while the arm is powered. He asks the
   next sheet to say how far a floating joint may travel, how the
   operator or the program notices, and what happens then. 30 degrees
   is a reporting threshold; the logs do not make it a safe clearance in
   every posture. The all-joint run gets its own review.

**The owner's decision: the operator's rule, no program stop.** His
decision of 2026-12-04 stands: a tracking run has no positional stop,
because a motion that goes on is safer than one that ends suddenly. The
large joints' sheet fixes what a floating part may do (the forearm's
roll: a quarter turn; any other floating part: about a hand's width at
the hand), he watches for it in the home move and in the motion, and
past it he ends the run with ENTER. In holds and steps the program's own
30 degree stop is unchanged.

### The reviewer's reading of the large joints' sheet (2026-12-07)

He supports the 5 degree step on the pan and the twist, the 10 degrees
on the tilt and the pause before each joint's first moving run, and
found four things in the sheet. Each was reproduced before the sheet
was changed.

- **The pan's track command was refused as printed.**
  `--evaluation-time 45` sets the window after the release marker; the
  run's length (45 s by default) has to hold the marker deadline (8 s),
  the window and a margin (2 s). The command needs `55` as its last
  argument. With it the program validates the motion and goes on to open
  the port. The twist's and the tilt's commands (35 s windows) fit the
  default. The lesson for every later sheet: each printed command is
  started once against a port that does not exist before the sheet goes
  out.
- **The floating forearm twist's roll in F4 was fast.** The sheet gave
  the median of the one-count stretches (4.75 degrees per second). In
  F4 the joint stood for 4.1 s after the marker, crept 10 degrees in the
  next 1.6 s, and went from 10 to 74 degrees in 1.3 s, 65 degrees per
  second at its fastest over 50 ms (1.14 rad/s, as this record already
  said). A roll like that is over before an operator can end it. The
  sheet now says so: a slow roll is ended with ENTER past a quarter
  turn, a fast or quickening one with the power cutoff at once, and what
  protects the arm in the fast case is the release (wrist straight,
  forearm untwisted within about an eighth of a turn, so that a quarter
  turn stays 22 degrees short of the joint's limit). The roll is judged
  against the forearm, since the pan and the tilt carry the gripper
  round.
- **An ENTER within one second of the one before is ignored,** and the
  ignored press restarts that second (`ENTER ignored`). The sheet tells
  the operator to wait a full second and tap once again, and that only
  `RUN OVER` confirms the torque is off.
- **The loose-neighbour screen of the pan's track had releases only 5
  degrees past and 30 before the first posture** (home moves up to
  3.9 s), while the sheet allows a release at the arm's front. The same
  scratch screen from 60 and 96 degrees before the first posture (home
  moves of 7.9 and 12.6 s, four plants each): all eight runs completed,
  error up to 1.51 degrees, the floating twist gave way by up to 2.55
  degrees at up to 0.33 rad/s. The sheet's step figures are now marked
  as the rigid screen's, and it names the flexible screen's result for
  the twist's 5 degree step (quiet in 23 of 32 stiffer cases, the speed
  stop in six) where the owner decides on that step.

**His reading of the second version (2026-12-07): the release check
could not tell untwisted from half a turn.** The second version had the
operator release the forearm twist within an eighth of a turn of zero by
the wrist's hinge against the elbow's. A hinge axis has no direction: at
+150 degrees the axes look 30 degrees apart, with 7 degrees left to the
limit. The third version sets a one-sided mark from the joint's own
signed reading instead: once, torque off, `x7_read` shows the angle, the
operator turns the hand to within 0.10 rad of zero, sets two marks in
one line (next to the elbow and on the wrist) and checks them at an
eighth of a turn each way. Before every first ENTER the marks are
checked; without a clear answer the run is left to its marker timeout.
The slow-roll limit is a quarter turn of the wrist's mark from where it
stood at release. The sheet no longer says that the release keeps a roll
well short of the limit: from within 45 degrees a quarter turn leaves 22
degrees, and a longer roll uses them up. The rest of the second version
he verified: the twelve commands on `build/`, the F4 timing (10 to 74
degrees in 1.32 s), the ENTER guard, and the added pan screens.

**His reading of the third version (2026-12-07): the marks resolve the
half turn, but the zero mark's tolerance was not in the margins.** A
mark set within 0.10 rad of zero (5.7 degrees) plus an eighth of a turn
by eye lets the release reach 50.7 degrees, which leaves 106.3 degrees
at release and 16.3 after a quarter turn, not the 112 and 22 the sheet
stated. The fourth version takes his proposal: the signed reading sets
the two edges of the release range on the fixed part of the forearm,
where the wrist's mark stands at +0.70 and -0.70 rad (each read within
0.02 rad, so 41.3 degrees at the most), and the wrist's mark must be
clearly between them before every first ENTER. That keeps the release
within 45 degrees with about 4 degrees for the eye, and the stated 112
and 22 degrees hold. The in-run rule is unchanged. He verified the
reader (`x7_read`: configuration order, signed radians, no torque
enable; ID 6 the fifth joint) and supports the sitting with this
change.

### The pan's first hold flickers, and the velocity hysteresis with candidate A on every joint (2026-12-07)

**Sitting 14 started and is paused after its first powered run.** The
probe was clean (1000.03 Hz, no read or write failure). P1, the shoulder
pan's hold under candidate A (`p1-hold.csv`), validates with
`check_float_log.py --pd`: no capped update, no limiter row, largest
feedback interval 1.14 ms, the other joints within 0.2 degrees, the
forearm twist released at +3.3 degrees, between its edge marks. The arm
was released with the upper arm leaning back 48 degrees and the elbow
bent 115 degrees. `pd_osc.py` raised `swinging-at-rest`, and the owner
saw the joint flicker and paused the sitting. The logs are not archived:
the sitting is not over.

**What the log shows,** over the 10 s from 2 s after the marker:

| Figure | The pan's hold (P1) | The wrist rotation's hold of sitting 13 |
|---|---|---|
| Reading, counts from the reference | -2 to +1 (4 percent, 35, 53 and 8 percent of the rows) | two values |
| Reading changes per second | 189 | 268 |
| Swing in each second, peak to peak | 3 counts, steady over the 24 s of the hold | 1 count |
| Feedback torque, ripple (RMS about its mean) | 37 mNm | 40 mNm |
| Feedback torque, largest | 0.12 Nm | |
| Of that, the damping term (Kd times the estimate) | 33 mNm RMS, 99 mNm at the most | |
| Of that, the proportional term | 8 mNm RMS, 25 mNm at the most | |
| Error power | 61 percent between 2 and 5 Hz, peak at 4.4 Hz | |

- **The ripple is the known one.** One count that flips within a
  millisecond reads as 0.4 rad/s behind the 3 ms low-pass, and the
  damping gain answers with 0.1 Nm. The wrist rotation's hold had the
  same ripple and stayed on two values.
- **The pan moves on it.** One count of error is 12 mNm of proportional
  torque. The pan's friction is of that order or below (0.01 Nm in
  September's log), so the joint creeps over a count boundary and the
  kicks carry it back: a slow swing of three counts, about 0.26 degrees.
  This is my reading of the log. It is not shown by a controlled
  experiment.

**The estimators replayed on P1's readings** (open loop: what each would
have output on the same readings, not what the joint would then have
done; the default's replay reproduces the logged estimate within
0.01 rad/s):

| Velocity estimate | Damping torque, RMS | Largest |
|---|---|---|
| As run: 3 ms low-pass, Kd 0.25 | 32.6 mNm | 98.6 mNm |
| 5 ms low-pass | 22.0 mNm | 69.5 mNm |
| 10 ms low-pass | 13.0 mNm | 44.3 mNm |
| 3 ms low-pass with half the damping gain | 16.3 mNm | 49.3 mNm |
| The option (hysteresis of one count and the 30 ms path) | 10.2 mNm | 103.4 mNm |
| Hysteresis alone | 8.6 mNm | 94.0 mNm |

The option's largest value is not smaller: these readings really move
over three counts, and a move of more than one count passes the
hysteresis as before. Whether the joint still creeps when the kicks are
gone is not answered by a replay.

**The owner's direction:** the hysteresis option for every joint with
candidate A.

**The change.** `x7_pd --level A --velocity-hysteresis` runs on every arm
joint, as a hold, with `--step` or with `--track`.

- **The estimate is the wrist ladder's, unchanged:** a hysteresis of
  1.01 counts in front of the difference and the 30 ms path for what it
  holds back (`arm_pd::kVelocityHysteresis`, `kVelocityResidualTau`,
  equal to `wrist_pd`'s). Every arm joint's encoder has the same count.
  The proportional term uses the raw reading, as before.
- **It is not the default.** Without the flag every run is as before.
- **Still refused before any bus contact:** the flag at a ladder level on
  the elbow, on the 100 Hz loop, and with `--breakaway`.
- **The run says so:** the controller line of the instructions ends
  `, velocity hysteresis on)`, the headline says
  `(velocity hysteresis on)`, and the log's `# pd:` line carries
  `vel_hyst_rad=0.0015493206 vel_res_tau_s=0.03`.
- **The checker** accepts that pair at `level=A` on any joint, and at a
  ladder level on the wrist only; an unknown value and half of the pair
  are refused as before. It does not replay the estimator: the header
  decides which estimate its verdict names (as on the wrist since
  2026-11-30).

**Simulation, with and without the option.** Every screen ran twice,
each case in its own process. Outputs and scripts are in
`~/rtctrl-dev-scratch/s14-20261207/hyst/`.

*The loose arm with a flickering encoder* (the scratch copy of the step
and track screens of the large joints' section, the floating joints near
the arm's friction; each reading one count high with probability 0.1,
which gives about 190 changes per second as in P1, or 0.5). The joint's
own step, friction 0.01 to 0.3 Nm, rotor 0.0075 and 0.02, both
directions: 16 runs on a large joint, 12 on a small one.

| Joint | Ripple at rest before the step, default [mNm RMS] | With the option | Largest feedback there, default [mNm] | With the option |
|---|---|---|---|---|
| Pan | 36 | 7.6 | 108 | 24 |
| Tilt | 34 to 45 | 7.4 to 9.1 | 167 | 109 |
| Twist | 34 to 41 | 7.4 | 158 | 24 |
| Elbow | 35 to 41 | 7.6 | 166 | 24 |
| Forearm twist | 34 to 44 | 6.2 | 197 | 20 |
| Wrist flex | 31 to 40 | 5.7 to 6.5 | 162 | 22 |
| Wrist rotation | 34 to 45 | 6.2 | 170 | 20 |

- With flicker on every second reading the ripple is 55 to 77 mNm with
  the default estimate and 10 to 18 with the option.
- **The step itself changes little:** case by case the fastest 50 ms
  mean agrees within 0.04 rad/s and the overshoot within one count, and
  the motion stop fires in the same cases (two of the elbow's sixteen,
  at 0.01 and 0.03 Nm of friction, with either estimate).
- **With the default estimate two of the wrist flex's twelve steps were
  not taken:** the flicker moved the joint, and the step's rest rule
  dropped the step. With the option all twelve were taken.
- The taught motion, 8 runs per joint, flicker 0.1:

| | Default estimate | With the option |
|---|---|---|
| Runs that arrive on the first frame and follow the motion | 47 of 56 | 56 of 56 |
| Tracking error in the runs both completed, pan, tilt, twist, elbow | | within 0.06 degrees of the default's |
| The same, forearm twist, wrist flex, wrist rotation | | up to 0.26 degrees more (0.37 to 0.63 on the forearm twist; the wrist rotation's RMS 0.32 to 0.54) |

  The nine runs that do not arrive break the arrival watch (0.5 rad/s):
  two one-count changes in consecutive readings read as 0.77 rad/s. On
  the arm every track run so far arrived, so the simulated flicker is
  harsher than the arm's in this respect: it is independent from one
  reading to the next, and the arm's sits on a count boundary.
- The small joints' larger error fits the missing dither: a flicker that
  shakes the joint helps it over its friction.

*The regular screens, no flicker.*

| Screen | Cases | With the option |
|---|---|---|
| The step on the rigid arm (`[joint_step]`) | 48 a joint, 336 | case by case the 50 ms mean within 0.03 rad/s and the overshoot within one count of the default's; no motion stop with either; 3 cases come to rest elsewhere (below) |
| The taught column on the rigid arm (`[joint_track]`) | 72 a joint, 504 | the same runs complete (60 of 72 on a large joint, 42 on a small one; the rest never arrive, friction at or over the cap); largest error within -0.26 to +0.08 degrees of the default's, the RMS within 0.05 but for one elbow case (0.21 more) |
| The step on the flexible joint (`[arm_flex_step]`) | 80 a joint, 560 | 15 cases that kept swinging are quiet; none gets worse; the motion stop fires in the same cases |
| The taught column on the flexible joint (`[joint_flex_track]`) | 48 a joint, 336 | 4 cases that ended on the speed stop complete; 1 that completed ends on the speed stop |

**Three of the 336 rigid steps come to rest where the overshoot ended.**
Friction holds the joint there, where with the default estimate it came
part of the way back: the twist 1.24 degrees from its new reference
instead of 0.45 (both directions, breakaway 0.2 Nm, sliding 0.1), the
elbow 3.10 degrees instead of 0.99 (breakaway 0.5 Nm). The feedback
there is under the breakaway friction in both, and there is no integral
term with either estimate; the default's ripple is what carried the
joint back.

The one flexible case that gets worse is the elbow with a rotor of 0.02 kg m^2,
30 Nm/rad (7.9 Hz) and one cycle of dead time. With the default estimate
it completes while still ringing 1.85 degrees peak to peak in the last
second; with the option the ringing grows to the stop (8.7 degrees).
This is the option's known cost, phase lag in the damping, at a mode
that is marginal already.

*The elbow's candidate checks* (`[elbow_pd_candidate]`, checks 1 to 7 of
2026-12-02, candidate A's column):

| Check | Default estimate | With the option |
|---|---|---|
| 1, 2: hold and release, without and with friction | rests within two counts in every run | the same (check 1: the overshoot 0.34 to 0.60 of the deflection against 0.36 to 0.61, at rest after up to 0.95 s against 0.96) |
| 3: flicker on every second reading, no friction: torque standard deviation (under 68 mNm) | 73.5 mNm, not met | 17.1 mNm, met |
| 3: the same, peak to peak | 357 mNm | 56 mNm |
| 3: with the elbow's friction | 56 mNm, 194 peak to peak | 12 mNm, 28 peak to peak |
| 4: twice the gains with 5 ms more dead time | settles in 3 of 3; 0.2 to 1.1 mrad peak to peak at the end | settles in 3 of 3; 1.5 to 1.9 mrad (one count) |
| 4: the gains themselves, 1 to 3 cycles of dead time | settles | settles |
| 5: 13 Hz gear mode | decays in 6 of 6 | decays in 6 of 6; in one cell a one-count toggle stays (link speed 0.022 rad/s against 0.02) |
| 5: 4.5 Hz mode | grows, ended by the motion stop after 0.42 s | the same |
| 6: motion stop under a 2 Nm load | acts | the same |
| 7: out and back | largest error 0.2 to 0.6 degrees | the same |

- **The margin corner is kept at candidate A.** On the wrist's ladder
  the option lost it (twice the top gain with 5 ms more dead time
  oscillated at 7 mrad); at candidate A the same stress settles, with one
  count of motion left.
- The regular cases of candidate A, run once with the option
  (`RTCTRL_VEL_HYST=1`, for exploration only): 1985 of 1986 assertions
  hold. The one that does not is the hold's growth ratio on the 13 Hz
  joint (last 2 s against the first 2 s): with the option the limit
  cycle comes in rare bursts, the first window has no feedback at all
  and the last has 4.2 mNm, where the default has 10.5 and 11.8.
- **A new regular case** asserts the hold with the option: with flicker
  on every second reading the largest feedback is 0.030 Nm, so the
  owner's figure of 0.12 Nm, not met with the default estimate
  (0.200 Nm), is met, and the ripple is 17.1 mNm (73 with the default);
  on the 13 Hz joint at most 0.025 Nm and under 10 mNm RMS at every
  rotor.

**On the emulator.** A hold with the option on each of the seven joints
(`pd_smoke.sh`: the six joints without the elbow's ladder in its joints
mode, the elbow in its reply mode): the console's two phrases, the
header's two values, the checker's verdict `velocity estimate with
hysteresis`, and four tampered copies refused for their own reasons.

**What this does not show.**

- Whether the pan stops creeping on the arm. The simulated loose joint
  with flicker stays within two counts with either estimate, so it does
  not reproduce P1's three-count swing; it reproduces the ripple.
- The option on a moving large joint on the arm. On the arm it ran on
  the wrist rotation only (2026-11-30, levels 1 to 3).
- Friction and elasticity together, as before.

**Not changed:** the default estimate, the gains, the caps, the steps,
the stops, the ladders. No run sheet uses the flag until the reviewer
has read this.

### The reviewer's reading of the option, and what it corrected (2026-12-07)

The reviewer read the change, the screens and the run sheet's fifth
version; he reran both log checkers on the pan's hold and the estimator
replay. He supports starting again at the pan's hold with the option, in
the holds, the steps and the tracks, and found no controller defect. The
friction scale proposed for the pan's creep (one count of proportional
torque, 12 mNm) stays a hypothesis. Four points of his reading, each
checked here before it was taken over:

**The run sheet gave two responses to the same visible motion.** Its
hold said to finish the run if the pan flickered again; its general rule
cuts the power on a tremble that lasts two seconds, and the pan's 4.4 Hz
flicker fits both. The sheet is revised before the next powered run.

**The estimate also decides a track's arrival.** `JointPd` uses the
velocity estimate in two places: the damping, and the arrival watch
before a track's motion (every enabled joint slower than 0.5 rad/s). The
step's rest rule reads the position. So the option also changes whether
a track starts, which is why more simulated tracks arrive with it. A
one-count change still enters the estimate, through the 30 ms path.

**The loose track screen's 56 of 56 counts completed trajectories.** In
that first round every run, with either estimate, also failed the
screen's own check of the floating joints' commands, once:

- the runner controls its first two samples at `t = 0` (the time origin
  latches on the first fresh sample);
- on the second, `JointPd` emits its previous command again, as it does
  for any duplicate time;
- the screen recomputed gravity from the new reading, which the flicker
  had changed by one count.

The check now compares with the command before it on a duplicate time
and stays exact, to the bit, on every advancing sample
(`joint_track_sim_test.cpp` and the scratch copy). Rerun:

| Screen | Cases | Result |
|---|---|---|
| Loose arm with flicker 0.1, both estimates | 112 | the same case lines as the first round, no failed check |
| The same, the pan released 60 and 96 degrees before the first posture | 8 per estimate | all complete; error up to 1.49 degrees, the floating twist gives way by up to 2.37 |
| In-tree `[joint_track]`, the pan, with the option | 72 | the same case lines as before, no failed check; no failed check with flicker 0.1 either |

**The twist's step on the flexible joint, counted with the option.** The
run sheet quoted the default estimate's figures. In its grouping (the
planted 13 Hz mode, or 30 Nm/rad and stiffer; 32 cases a joint):

| Joint, step | Estimate | Quiet | Speed stop | Still swinging | Fastest 50 ms mean among the quiet [rad/s] |
|---|---|---|---|---|---|
| Twist, 5 degrees | default | 23 | 6 | 3 | 1.26 |
| Twist, 5 degrees | option | 25 | 6 | 1 | 1.38 |
| Pan, 5 degrees | either | 32 | 0 | 0 | 1.11 |
| Tilt, 10 degrees | either | 32 | 0 | 0 | 1.62 |

The six speed stops are the same cases with either estimate (30 Nm/rad
with a rotor of 0.01 or 0.02, and 13 Hz with a rotor of 0.005). My
summary script had grouped by "29 Nm/rad and stiffer", which left the
twist's two 13 Hz cases with the smallest rotor (26.1 Nm/rad) out of the
group; the case-by-case comparisons above do not depend on the grouping.

The elbow's flexible track case that the option loses (rotor 0.02,
30 Nm/rad, one cycle of dead time) stays open for the elbow's own work.

### Sitting 14 resumed: the pan is quiet on its release reading and swings after a step, and references at rest on the encoder grid (2026-12-08)

Sitting 14 went on with the sheet's sixth version, every run with
`--velocity-hysteresis`. Three powered runs on the shoulder pan, then a
pause. Logs in `~/rtctrl-hw/near1k-s14-20261207/` (`p1h-hold.csv`,
`p2h-step-pos.csv`, `p3h-step-neg.csv`, `probe2.csv`, `probe3.csv`); the
sitting is not over and nothing is archived.

**The hold (P1h) against the first hold (P1),** the same 10 s from 2 s
after the marker. The release posture was close to P1's (the upper arm
leaning back 47 degrees, the elbow bent 102):

| Figure | P1, default estimate | P1h, with the option |
|---|---|---|
| Reading, counts from the reference | -2 to +1 | -1 to +1 |
| Rows off the reference | 47 % | 0.7 % (66 single rows) |
| Reading changes per second | 189 | 13 |
| Feedback torque, ripple (RMS) | 37.0 mNm | 2.0 mNm |
| Feedback torque, largest | 0.123 Nm | 0.025 Nm |

The owner saw no flicker and heard nothing unusual. The checker accepts
the log, `pd_osc.py` raises no flag, the other joints stay within 0.3
degrees.

**The two steps (P2h positive, P3h negative).** Both are taken and both
arrive:

| Figure | P2h, +5 degrees | P3h, -5 degrees |
|---|---|---|
| 90 % of the step after | 0.107 s | 0.100 s |
| Overshoot | 0.89 degrees | 0.98 degrees |
| Fastest 50 ms mean | 0.92 rad/s | 0.92 rad/s |
| Largest feedback torque | 0.698 Nm, no capped update | 0.698 Nm, no capped update |
| The floating twist | within 1.0 degree | within 0.5 degree |
| Before the step: ripple (RMS) | 1.5 mNm | 1.1 mNm |
| After the step: ripple (RMS), largest | 24 mNm, 0.127 Nm | 24.1 mNm, 0.131 Nm |
| After the step: reading changes per second | 193 | 239 |
| After the step: the readings, counts from the reference | -1.89, -0.89, +0.11, +1.11 | -2.11, -1.11, -0.11, +0.89 |

- **After either step the pan swings again,** over three to four counts
  at about 6 Hz, for as long as the run lasts. The owner saw it both
  times ("it held silently until enter and flickering after the negative
  step") and judged it harmless; `pd_osc.py` raises `swinging-at-rest`
  and `rings` on both logs.
- **The owner let P3h finish knowing the swing was expected.** The
  sheet's exception covered the pan's hold only, so this run went beyond
  the sheet. It is recorded here as it happened.

**What the five stretches have in common.** In the three quiet ones (the
hold, and each step run before its step) the reference is the release
reading, a point of the encoder's grid. In the two swinging ones it lies
between two counts: 5 degrees are 56.889 counts, so the stepped
reference is 0.11 count from the nearest reading and 0.89 from the next.
The reading can never equal such a reference. With 12 mNm of
proportional torque per count, the feedback is never zero, and a joint
whose friction is smaller than that is pushed across a count boundary
again and again. Five of five stretches fit this. It is not a controlled
comparison: a step also precedes both swinging stretches, and nothing
separates the two.

**In simulation the effect is there, and milder than on the arm.** The
pan's 5 degree step with the option, friction on the pan of 0.001 to
0.005 Nm (with 0.01 Nm and more nothing hunts). The figures are the
window from 2 s after the step:

| Screen | Reference after the step | Cases that hunt | Swing | Changes per second | Ripple (RMS), largest |
|---|---|---|---|---|---|
| Loose arm, no flicker (12 cases) | between counts | 5 | 1 count | 18 to 25 | 4.7 to 7.5 mNm, 23 mNm |
| The same | on the grid | 0 | none | 0 | 0.0 mNm |
| Loose arm, flicker 0.1 (12 cases) | between counts | 12 | 1 to 2 counts | 183 to 210 | 7.5 to 12.4 mNm, 31 mNm |
| The same | on the grid | 12 | 1 to 2 counts | 183 to 201 | 7.5 to 10.7 mNm, 28 mNm |
| In-tree rigid screen, rotor 0.005 (8 cases) | between counts | 2 | 1 count | 17 to 18 | 6.1 to 6.4 mNm, 23 mNm |
| The same | on the grid | 0 | none | 0 | 0.0 mNm |

- **Without reading flicker the grid removes the hunting** in every case
  that shows it.
- **With a reading that flickers on its own the grid changes nothing:**
  the flicker moves the reading whatever the reference is.
- **The simulation does not reproduce the arm's figures** (one count and
  7 mNm against three to four counts and 24 mNm). So it supports the
  direction of the reading above and not its size; the arm decides.
- The in-tree screen's cases with a rotor of 0.02 or 0.05 kg m^2 and
  this little friction are still ringing from the step inside the window
  (they settle after 1.6 to 2.6 s) with either reference, and say
  nothing about the rest.
- Outputs: `~/rtctrl-dev-scratch/s14-20261207/grid/`. The hidden screens
  take the grid from `RTCTRL_REF_GRID=1`.

**The change: `x7_pd --level A --rest-on-grid`.**

- **What it does:** `JointPd::setReferenceGrid` places every reference
  that is at rest (reference velocity zero) on the nearest point of a
  grid through the anchor: `anchor + grid * round((q_ref - anchor) /
  grid)`, with the grid one encoder count (`arm_pd::kReferenceGrid`,
  2 pi / 4096 rad). A hold is not changed, to the bit. A step lands 57
  counts from the anchor (5.01 degrees) where the table says 5 degrees
  and 114 (10.02 degrees) where it says 10. A moving reference is not
  touched.
- **Where it is offered:** with candidate A on every joint, in a hold or
  with `--step`. Refused before any bus contact at a gain level, with
  `--track` and with `--breakaway`. A track's hold phases would need the
  checker to replay the reference on the grid; that is left until the
  steps have been seen on the arm.
- **Not the default:** without the flag every run is as before, and the
  setter defaults to no grid.
- **The run says so:** the controller line and the headline carry
  `references at rest on the encoder grid`, the log's `# pd:` line ends
  with `ref_grid_rad=0.00153398079`.
- **The checker** accepts that key at `level=A`, with the release
  anchor, in a hold or a step, with the table's value only, and then
  requires the stepped reference to be the anchor plus the rounded step.
  A log without the key is checked as before, so a key removed from a
  grid run, or added to a run without the grid, is refused on its step
  rows.
- **`pd_step.py`** refused such a log at first: it compares the
  column's step with the header's amplitude within 1e-6 rad, and 57
  counts are 0.01 degree more than 5 degrees. With `ref_grid_rad` in the
  header it now compares with the amplitude rounded onto that grid;
  every measure is taken against the reference in force, as before.
  `pd_osc.py` and `pd_phases.py` read the log unchanged.
- **Tests:** three unit cases (the hold and both steps, a moving
  reference to the bit against a controller without the grid, the
  setter's refusals); on the emulator the elbow's step and the pan's
  step with both options (the console's words, the header, 114 and 57
  counts in the log, the checker's verdict, the tools on the pan's log),
  three tampered copies and the refusals; `pd_step.py`'s regressions
  (a grid log either way, the key removed, the key added, a key that is
  no grid).

**Two failed reads, cause not known.** P1h and P2h each lost one read
(a feedback interval of 6.03 ms, 8.35 s after the marker, and one of
7.00 ms, 15.73 s after it); P3h and the probes before and after lost
none. Each run tolerates three in a row and went on.

- The 14 powered logs of sittings 11 to 13 from the day before (313 s)
  have no interval over 1.25 ms, and none of the 75 earlier reply-paced
  logs has a failed read.
- Nothing found so far marks the two moments. One falls in a quiet hold,
  the other 7.7 s after the step, in the swinging stretch; the rows
  before and after are ordinary; neither cycle is one of the full reads
  (every hundredth); the host's journal has no entry within 10 s of
  either. Both intervals are what one lost read costs by design (the
  3 ms budget, the 2 ms guard, then the recovery read), so their length
  does not tell a late reply from a damaged one.
- `x7_pd` did not record what kind of failure a lost read was. The
  port's own counters have it (`dxl::Port::boundedReadStats()`), so the
  console's reply summary now ends with a line of them:
  `bounded read: N reads, N timeouts, N malformed (last fault: ...), N
  servo errors, N recoveries, N guard waits`. The log's footer is not
  changed. The next run that loses a read says whether the reply was
  late or damaged.

### The reviewer's reading of the grid change, and what it corrected (2026-12-08)

The reviewer supports going on at the pan's positive step with the grid
after a clean probe, the negative step after that log is read. He found
no controller blocker, agrees with anchoring the grid on the release
reading and with leaving tracks out, and reran the three unit cases and
`pd_step.py`'s regressions. He corrected the explanation above in one
point and the sheet in three. Each was checked before it was taken over.

**The proportional residual is below one count of current.** The section
above says that with the reference between two counts "the feedback is
never zero" and the joint "is pushed across a count boundary again and
again". On the nearest reading that is wrong as a statement about the
command:

- the residual there is 0.111 count, 1.36 mNm at 8 Nm/rad;
- one count of goal current is 5.92 mNm on the pan's command scale
  (2.69 mA x 1.783 Nm/A / 0.810455);
- so the residual alone rounds to no current. In the 13.1 s after P2h's
  step, 831 of the 1066 rows on the nearest reading with an estimated
  speed under 0.01 rad/s carry a goal current of zero counts.

What holds is the weaker statement: the proportional term cannot reach
zero. The readings one count away and the damping term are what produce
current there.

**The simulation's support does not survive this.** The screens above
apply the commanded torque as it is. With the stepped joint's command
rounded to multiples of 5.918 mNm, as the register rounds it (the
scratch copy `screens/hyst_track_test_r4.cpp`, `RTCTRL_CMD_COUNT_NM`),
the pan's 5 degree step with the option, friction 0.001 to 0.02 Nm, 20
cases each:

| Reference after the step | Reading flicker | Cases that hunt | Ripple (RMS) |
|---|---|---|---|
| Between counts | none | 0 | 0.0 mNm |
| On the grid | none | 0 | 0.0 mNm |
| Between counts | 0.1 | 20 | 7.5 to 11.4 mNm |
| On the grid | 0.1 | 20 | 7.5 to 11.1 mNm |

The hunting in the earlier table needed a torque the arm's command
cannot express. So the simulation now gives no reason to expect a
difference, and what remains is the arm's own record: three quiet
stretches with the reference on a reading, two swinging ones with it
between two, and a step before both of the latter. The two steps with
the grid are still the cheapest way to tell these apart: they move the
endpoint by 0.0098 degree and change nothing else. A pan that swings
again would point at the step itself, or at where the joint comes to
rest after a motion. Outputs: `~/rtctrl-dev-scratch/s14-20261207/grid/`
(the files ending in `-cmdcount.txt`).

**The taught motion's two rests are not alike.** In counts of the
encoder:

| Joint | First posture | Last posture |
|---|---|---|
| Shoulder pan | +1092.0000 | -166.0535 |
| Upper-arm twist | -158.0000 | +89.0000 |
| Shoulder tilt | -182.0000 | -293.9465 |

The first posture is a reading on all three joints (the file was taught
from readings). Only the pan's and the tilt's last posture lie off a
reading, by 0.05 count. So the sheet's sentence that both rests of a
track lie between two counts was wrong for the first.

**`pd_osc.py` does not judge the rest on the first posture.** It counts
the phase `rest` with the moving phases, so a swing confined to that
second raises no `swinging-at-rest`. Those rows are read on their own
after a track run, and the operator's observation stays part of the
check.

**Failed reads, two wordings.** The loop ends on the third failed read
in a row (it tolerates two); and a timeout in the port's counters means
that no complete reply was accepted within the budget, which does not
establish that the servo answered late.

**The comparison of the new steps with the old.** Each direction against
its own baseline over a common elapsed window from 2 s after the step
(the baselines have 13.09 s after the positive step and 8.15 s after the
negative one): reversals per second, the reading's travel peak to peak
in counts, the feedback's ripple, and what the owner saw.

### The pan's step with the grid is not taken: a hold on a reading swings too (2026-12-08)

After a clean probe (`probe4.csv`: 60 s, no failed read) the owner ran
the pan's positive step with both options (`p2g-step-pos.csv`). He saw
the flicker from his first ENTER on. The step was not taken: the pan was
not within one count of its anchor for the half second before the step's
time. The run ended on its 30 s window, the owner caught the arm, and
nothing looked or sounded dangerous to him. The checker accepts the log;
`pd_osc.py` raises `swinging-at-rest` and `step-missing`; no read
failed; the other joints stay within 0.4 degree.

**So the whole run is a 30 s hold with the reference on a reading, and
it swings** as the pan did after its two steps: over three to four
counts, 217 to 232 reading changes per second, a ripple of 22 to
24 mNm, 0.141 Nm at the most. In a hold `--rest-on-grid` changes
nothing, so this is the same controller as in P1h, which was quiet.
**The reading that the swing comes from a reference between two counts
is refuted:** a reference exactly on a count swings as well.

**What the seven stretches of the pan have in common instead.** Each
from 2 s after its start (the marker, or the step):

| Stretch | Velocity estimate | Reference | Rows on the reading nearest the reference | Mean error [counts] | Mean feedback [mNm] | Ripple (RMS) [mNm] |
|---|---|---|---|---|---|---|
| P1, hold | default | on a count | 53 % | -0.35 | +4.4 | 37.0 |
| P1h, hold | hysteresis | on a count | 99 % | 0.00 | 0.0 | 2.0 |
| P2h, before the step | hysteresis | on a count | 100 % | 0.00 | 0.0 | 1.5 |
| P2h, after the step | hysteresis | 0.11 count off | 38 % | -0.44 | +5.4 | 24.0 |
| P3h, before the step | hysteresis | on a count | 100 % | 0.00 | 0.0 | 1.1 |
| P3h, after the step | hysteresis | 0.11 count off | 41 % | -0.41 | +5.0 | 24.1 |
| P2g, hold | hysteresis | on a count | 44 % | -0.43 | +5.3 | 21.9 |

- **In all four swinging stretches the reading straddles the count
  boundary just below the reference,** and the feedback supplies about
  +5 mNm on average: close to one count of goal current (5.9 mNm). In
  the three quiet ones the reading stays on the reference and the mean
  feedback is zero.
- **A reading of this, not shown:** something pulls the pan in its
  negative direction with about 5 mNm (a base that is not level, the
  cables; not known). A PD on counted positions can answer with nothing
  while the reading is the reference and with about 12 mNm one count
  below it, so it alternates between the two at the boundary. Where
  friction happens to hold the joint inside a count, it is quiet. In
  P2g the reading already flickered between two counts in the second
  before the marker, and the anchor took the upper one.
- The positive step's rest after an overshoot from above lies on the
  lower boundary too (P2h), which a joint simply parking where the
  command vanishes would not do. That is the one observation that
  speaks for a pull and against mere parking.
- The swing over three to four counts grows out of the one-count
  flicker within about 2 s in P2g. Presumably the damping term's kicks
  (up to 0.14 Nm) set in once a reading jumps by two counts, past the
  hysteresis; this was not separated out.

**What follows for the option.** `--rest-on-grid` did what it says and
is not a remedy for this. It stays in the tree as an option that is off
by default; no run so far gives a reason to use it.

### Sitting 14, block U: the twist holds, steps and follows its column, and the floating forearm rolls a quarter turn (2026-12-08)

The owner set the pan's negative step with the grid aside (the test it
belonged to was answered) and went on with the upper-arm twist, on the
sheet's eighth version: a hold, two steps and the taught column
(`u1h-hold.csv`, `u2g-step-pos.csv`, `u3g-step-neg.csv`,
`u4h-track.csv`). All four with the velocity hysteresis; the two steps
also with `--rest-on-grid`, which the sheet's commands still carried.
The checker accepts all four logs, and no read failed in any.

**The hold is quiet.** In the 10 s from 2 s after the marker 0.7 % of
the rows are off the reference (single rows, one count), the reading
changes 14 times a second, the feedback's ripple is 2.1 mNm and its
largest value 0.025 Nm. `pd_osc.py` raises no flag.

**Both steps are taken, arrive, and rest without flicker:**

| Figure | U2g, +5 degrees | U3g, -5 degrees |
|---|---|---|
| At rest after | 0.38 s | 0.35 s |
| Overshoot | 1.49 degrees | 0.97 degree |
| Fastest 50 ms mean (the program's) | 0.75 rad/s | 0.80 rad/s |
| Fastest 10 ms encoder speed | 0.92 rad/s | 1.53 rad/s |
| Largest feedback torque | 0.687 Nm, never capped | 0.712 Nm, never capped |
| Rests short of the reference by | 1 count (0.09 degree) | 5 counts (0.44 degree) |
| The floating pan | 0.35 degree | 0.35 degree |

- The twist rests on one reading after either step, held by friction
  against a steady push (about 12 mNm after the positive step, about
  60 mNm after the negative one, where it came back past the reference
  after the overshoot and stuck). So this joint's friction is at least
  0.06 Nm in that place, and it shows none of the pan's swing.
- Neither step came near the motion stop or kept swinging, which the
  springy screen had allowed for in 7 of 32 cases. The pan recoiled by
  a tenth of what the rigid screen gave.

**The taught column is followed** (`pd_track.py`: COMPLETED):

| Figure | U4h |
|---|---|
| Home move | 13.6 degrees in 1.78 s |
| On the first posture when the motion starts | 0.53 degree off (6 counts) |
| Error in the motion: largest, RMS | 1.25 degrees (3.9 s in), 0.57 degree |
| The twist's fastest 50 ms mean | 0.46 rad/s |
| Feedback torque, largest | 0.280 Nm; no bound acted |
| At rest after the motion | 0.35 degree off (4 counts), on one reading |

Both rests are quiet: on the first posture the reading stays on one
count (read from the rows, since `pd_osc.py` counts that second with
the motion), and after the motion as well.

**The floating forearm twist (servo ID 6) rolled 91.5 degrees.**
`pd_osc.py` raises `passive-travel` for it.

- Released at +0.9 degree (between its marks), the wrist bent 9 degrees.
- It stood for 3 s, crept at 5 degrees per second from the start of the
  home move, and stood at +17 degrees 7.0 s after the marker.
- **Then it rolled from 17 to 92 degrees in about 1.6 s** (57 degrees
  per second at its fastest over 100 ms; the program's 50 ms mean is
  1.04 rad/s), while the twist's reference went from -14 to -29
  degrees, 1.2 to 2.8 s into the motion.
- It stood at +92 degrees for the rest of the run, 65 degrees from the
  joint's limit, and did not come back when the twist returned.
- This is the roll of sitting 13's wrist run (75 degrees, 65 degrees
  per second), now a little past the sheet's quarter turn. The sheet
  stops the sitting on it until the log is read. The twist's own
  figures above are not touched by it. Why the forearm rolls under the
  float is not known; it is a joint that only floats in these
  single-joint runs.

### Sitting 14, block T and the pan's track: the tilt steps well and follows badly under load, the pan follows within a degree and swings in both rests (2026-12-08)

The owner went on with the shoulder tilt (`t1h-hold.csv`,
`t3g-step-neg.csv`, `t2g-step-pos.csv`, `probe5.csv`, `t4h-track.csv`)
and then ran the pan's taught column (`p4h-track.csv`). The checker
accepts every log; no read failed.

**The release posture differs from the sheet's.** In all of this
sitting's runs the owner released with the upper arm leaning back by 47
to 58 degrees and the elbow bent about 107 degrees (he confirmed the
direction: a positive tilt is leaning back, as the model has it). From
there the tilt's negative step is the lifting one, so it was run first.
The second step and the track were released near upright.

**The tilt's hold (T1h, released 58 degrees back)** raises no flag. The
reading alternates between the reference and one count below it (a
third of the rows), with +4 mNm of feedback on average, 0.023 Nm at the
most: the pan's signature at the lower boundary, but it stays within
one count for the whole run.

**Both steps of 10 degrees are taken and come to rest without a swing:**

| Figure | T3g, -10 degrees (39 to 29 back) | T2g, +10 degrees (5 to 15 back) |
|---|---|---|
| At rest after | 1.01 s | 0.89 s |
| Overshoot | 3.16 degrees | 2.37 degrees |
| Fastest 50 ms mean (the program's) | 0.92 rad/s | 0.64 rad/s |
| Feedback at the 1.0 Nm cap | 101 rows (0.11 s) | 207 rows (0.22 s) |
| Rests | on the reference | 2 to 3 counts past it |
| The floating twist | 3.7 degrees | 1.6 degrees |

The cap at the start is expected: 10 degrees ask for 1.4 Nm.

**The tilt's track completes and follows badly (T4h, released near
upright):**

| Figure | T4h |
|---|---|
| Home move | 15.8 degrees in 2.07 s, up to 4.8 degrees behind |
| On the first posture when the motion starts | 0.62 degree off (7 counts) |
| Error in the motion: largest, RMS | 8.20 degrees (1.8 s in, the lift of 9 degrees), 3.70 degrees |
| Feedback at the 1.0 Nm cap | 641 rows, all in the lift |
| Largest applied torque (feedback and feedforward) | 1.21 Nm; neither the feedforward's bound nor the effort limit acted |
| At rest after the motion | 4.13 degrees above the reference, the feedback steady at 0.60 Nm |
| The other joints | within 0.4 degree; no roll of the forearm |

- **The tilt resists in both directions here.** In the lift it stays
  behind with the feedback at its cap; when the reference lowers, it
  stays above it, and at the end 0.60 Nm of push does not move it
  (0.6 Nm over 8 Nm/rad is the 4.1 degrees).
- **Its steps showed none of this** (at rest within a quarter of a
  degree), with the arm upright or leaning back and the forearm folded
  over the shoulder. In the track the upper arm leans 16 to 26 degrees
  forward with the forearm reaching out.
- **A reading, not shown:** a resistance that grows with the gravity
  load the joint carries (the gear's losses), so that a gravity term
  calibrated at rest leaves a band of several tenths of a Nm on either
  side. A gravity term that is simply off would leave an error of one
  sign at neighbouring postures, not both.
- **What it means for the all-joint run:** candidate A (8 Nm/rad, 1 Nm)
  does not carry the tilt along this motion. It needs a stiffer gain, a
  higher cap, a friction term that fits the load, or several of them.

**The pan's track completes and follows within about a degree (P4h,
released 13 degrees left of the front):**

| Figure | P4h |
|---|---|
| Home move | 83.1 degrees in 10.9 s, a steady 0.6 degree behind |
| On the first posture when the motion starts | 0.18 degree off (2 counts) |
| Error in the motion: largest, RMS | 1.08 degrees (1.3 s in), 0.53 degree |
| The pan's fastest 50 ms mean | 0.71 rad/s |
| Feedback torque, largest | 0.288 Nm; no bound acted |
| At rest after the motion | on the reference on average |
| The other joints | the twist 0.6 degree, the rest 0.1; no roll of the forearm |

- **The pan swings in both rests,** as after its steps: on the first
  posture (a reference on a count) over three counts with 11 reversals
  in the second and 0.130 Nm at the most; after the motion (0.05 count
  off a count) over three to four counts, 12 reversals a second, a
  ripple of 27 mNm, 0.145 Nm at the most. `pd_osc.py` raises
  `swinging-at-rest` and `rings`. In the 3 s before the home move, on
  its release reading, it is quiet.
- **During the motion the owner saw the pan flicker** and judged it
  harmless. The rows have 3 to 9 reversals of the reading's error in
  each second of the motion and a ripple of 35 to 95 mNm.

**Timing.** The probe before T4h is clean (largest interval 1.22 ms).
Three powered runs have long feedback intervals without a failed read:
T2g three of them 1.5 s after its step (1.54, 1.64 and 3.03 ms, the
last at the read's 3 ms budget), T4h two (the larger 2.00 ms), P4h one
(1.70 ms). The host's journal is empty at T2g's. None of the sitting's
five probes has a feedback interval over 1.22 ms.

**The owner closed sitting 14 on 2026-12-08.** Its 25 files are archived
with their inventory (`near1k-s14-20261207/` in the
[data archive](data-archive.md)).

### Sitting 14 read again: the tilt stood still in its track, and the reviewer's reading (2026-12-08)

After the sitting the tilt's track log was read row by row for the next
proposal, and the reviewer read the sitting's report. He supports moving
on to the design review of the all-joint run and keeps the powered
all-joint run pending. He verified the 25 checksums and reran the
checker on the ten powered logs from P2g on. Each of his figures was
reproduced from the logs before it was taken over. The section above
stays as it was written; what was wrong or missing in it is said here.

**The tilt did not lag in T4h: it stood still.** The section above says
that the tilt "follows badly", "stays behind" and "resists in both
directions". The rows show a joint that stands through nearly all of
the run:

| Stretch | Length | Where the tilt is | Torque applied beyond the gravity term |
|---|---|---|---|
| From the home move's end through the first 10.0 s of the motion | 11.3 s | stands 15.4 degrees forward | between -0.96 and +1.21 Nm |
| One slip | 0.4 s | 6.3 degrees further forward | -0.94 Nm when it starts |
| From there to the end of the run | 12.8 s | stands 21.7 degrees forward | between -0.93 and -0.21 Nm |

("Beyond the gravity term" is the request minus the gravity term, the
feedback and the feedforward together. The gravity term is fitted on the
rows whose reference rests, where the feedforward is zero; the fit leaves
no residual. Script and output:
`~/rtctrl-dev-scratch/s14-20261207/tilt/`, `stands.py` and
`t4h-stands.txt`.)

- **It never lifted.** The lift of 9 degrees at the motion's start did
  not happen. During the 641 rows with the feedback at its cap the
  reading stays within two counts, and the servo draws the current it is
  told (median goal and present current: 290 and 291 counts).
- **The errors in the table above are a standing joint's:** the 8.20
  degrees are the reference leaving it, and the 4.13 degrees at the end
  are 0.58 to 0.60 Nm of feedback that does not move it.
- **Why the run still says completed:** both errors are inside the
  track's 20 degree loss threshold.
- **What the 1.21 Nm are, and are not** (the reviewer): the command
  beyond the modelled gravity. They are not a measured breakaway torque.
  The run cannot tell a friction that grows with the load from a gravity
  term that is off in this posture, or both together. The argument of
  the section above against a gravity error (one sign at neighbouring
  postures) assumed a joint that moves; for a standing joint it does not
  hold, and it is withdrawn.
- **The criterion for the tilt's next test** (the reviewer): the lift
  in the loaded posture, reproduced. A stiffer gain alone adds nothing
  on rows that are already at the cap; the cap has to rise with it.

**Each time the tilt broke away downward, the push was half the gravity
term.** The home move was not a smooth motion either: the tilt went
down in two slips with a stand between them. With the stand before the
slip in the motion that makes three breakaways in the lowering
direction, at three postures:

| Stand at | Gravity term there | Push beyond it when the tilt broke away | Ratio |
|---|---|---|---|
| 0.2 degree forward (the release) | 1.29 Nm | -0.68 Nm | 0.53 |
| 8.8 degrees forward | 1.63 Nm | -0.84 Nm | 0.51 |
| 15.4 degrees forward | 1.87 Nm | -0.94 Nm | 0.50 |
| 21.7 degrees forward | 2.07 Nm | none: it held through -0.93 Nm | 0.45 was not enough |

- **The last row is a lower bound** (the reviewer's wording): at 21.7
  degrees forward the joint held through a downward command of 0.93 Nm
  beyond the gravity term, so starting it down there takes more than
  0.45 of the gravity term. The three rows above it are onsets.
- **While it slid down, the resistance was 0.28 to 0.29 of the gravity
  term** (the mean push beyond the gravity term over each of the three
  slips, which start and end at rest: -0.41, -0.51 and -0.56 Nm at 1.48,
  1.75 and 1.98 Nm): a little over half of what started it.
- **Lifting was asked once,** at 15.4 degrees forward: 1.21 Nm, 0.65 of
  the gravity term there, did not move the joint. What does is not
  known.
- **The steps fit the same picture with a light load.** Over the swings
  of T3g (gravity term between -0.34 and +0.22 Nm) the mean feedback
  balances a resistance of about 0.2 Nm in either direction. Over T2g's
  lifting swing (gravity term 1.02 falling to 0.43 Nm) it is 0.42 Nm
  (`swing_balance.py` and `steps-balance.txt` in the same directory).
- **A reading, with its limit:** the tilt resists in both directions,
  and by an amount that grows with the gravity term it carries: about
  0.2 Nm unloaded, about half the gravity term against lowering, more
  than 0.65 of it against lifting. A gravity term that is merely too
  large or too small would make one direction easier, which the rows do
  not show; it can still shift the band, and by how much these logs
  cannot say. Candidate A's 1 Nm cap and its friction feedforward of
  0.2 Nm are sized for the unloaded joint.

**T2g raised `at-the-cap`, and the section above does not name it.**
207 capped rows in one second after the step are over the sheet's 200,
which stops the sitting for a look. The log was read as the step's
expected saturation (10 degrees ask for 1.4 Nm) and the sitting went on.

**The pan: three limits on what the sitting shows** (the reviewer):

- **No step with the grid was ever taken on the pan.** P2g's step was
  refused and P3g was not run. P2g and P4h's first rest show that a
  reference on a count can swing; what rounding the endpoint of a step
  does is still unmeasured. `--rest-on-grid` stays off by default.
- **The mean error and the mean feedback are one observation.** In the
  swinging stretches the reading sits 0.43 count below the reference on
  average; at 8 Nm/rad that is +5.3 mNm, which is the mean feedback
  found. The agreement says what the controller did. It does not show a
  pull from a cable, a tilted base or friction, and the "pull" reading
  has no support of its own.
- **A simulation of a pull counts only if it gives both runs:** the
  quiet hold (P1h) and P2g's onset, size and reversal rate, with the
  same settings. The one made so far (a pull of 5 mNm, the command in
  the servo's steps of current) gives a hunt over one count with a
  ripple of 10 to 12 mNm, not the arm's three to four counts. It fails
  that test.

**Three departures from the run sheet, as they happened:**

1. **P4h was finished while the pan flickered during the motion.** The
   sheet's exception covers the known swing while the pan rests. The
   owner saw the flicker and judged it harmless. For later sheets he
   decided (2026-12-08): with the pan's known flicker during a motion
   the run may go on, and the power cutoff is not needed.
2. **U4h went on past the sheet's rule for a rolling forearm.** The
   floating forearm twist (servo ID 6) passed 30 degrees 7.39 s after
   the release and 90 degrees at 8.66 s, and the run went on for 17.2 s
   to its planned end, with the forearm standing at +91.5 degrees. Its
   fastest 50 ms mean was 1.04 rad/s, under the program's 2 rad/s stop.
   The sheet asks for ENTER on a slow roll past the quarter turn and
   for the power cutoff on a fast one; neither was used. The owner saw
   the roll, saw it stop soon, and let the run continue. The reviewer
   asks to revisit the response before another track with a floating
   forearm; the owner's standing decision (2026-12-04) is that a track
   has no stop on position. This is not decided, and no single-joint
   track is planned next. In the all-joint run the forearm twist has its
   own PD, and U4h says nothing about how that holds the roll.
3. **U4h and P4h started outside the sheet's posture.** The upper arm
   leaned back 52 and 47 degrees with the elbow bent 107 degrees, where
   the sheet's tables and the screens behind them assume an upper arm
   near upright and the elbow at a right angle.

**The long feedback intervals, read more closely** (the reviewer). Six
in all (T2g three, T4h two, P4h one), each with the feedback sequence
advancing by one and no failed read.

- **T2g's 3.026 ms** is the time between two feedback stamps. The
  command was submitted 0.019 ms after the first, so 3.007 ms pass
  between the submission and the next stamp. The section above set this
  beside the read's 3 ms budget, which bounds another interval; the
  comparison says nothing by itself.
- **T4h's two** fall before the home move, so neither coincides with
  the lift that did not happen.
- **What would narrow it:** the powered loop recording, as the probe
  does, when a read starts, when the instruction returns and when the
  reply is complete.

### Candidate A's figures can be set for a run: x7_pd --gains (2026-12-08)

**Why.** Sitting 14 left two questions that need other figures than
candidate A's. In the pan's swing at rest the damping term supplies the
larger part of the feedback (P2g, and P4h's rest after the motion: 17
to 20 mNm RMS against the proportional term's 12 mNm, peaks of 0.107 Nm
against 37 mNm); whether a smaller damping quiets it only the arm can
say, since no simulation so far reproduces the swing. The tilt stood
still through its taught motion in a loaded posture with 8 Nm/rad and a
1 Nm cap (T4h, the section above). Until now each other figure meant a
change of `arm_pd::kJoints` and a new build; the option sets them for
one run and leaves the table as it is.

**What the option does.** `x7_pd --level A --gains KEY=VALUE[,...]`, on
every joint, in a hold, with `--step` and with `--track`, together with
`--velocity-hysteresis` and `--rest-on-grid` where those are allowed:

- **The keys:** `kp` [Nm/rad], `kd` [Nm s/rad], `cap` [Nm], and with
  `--track` also `ff_friction` [Nm] (the track feedforward's friction
  level) and `effort` [Nm] (the track's bound on feedback and feedforward
  together). Any non-empty subset; a key not given keeps the joint's row
  of the table.
- **Values in force:** taken to nine significant digits (the log's
  precision, so that the log carries exactly what ran), they replace
  candidate A's figures wherever those are used: the controller's gains
  and cap, the summary's cap, the track's friction level and effort
  limit, and the console's texts.
- **Refused before any bus contact,** each with one line naming the
  reason: the option given twice or without a value, an empty list, an
  item without `=`, an unknown key, a key twice, a value that is not a
  finite number or outside the joint's bounds (the line names the key,
  the value and the range), at a gain level, with `--breakaway`,
  `ff_friction` or `effort` without `--track`, a track whose effort
  limit (given or the table's) is below the cap (given or the table's),
  and a list in which every value is the table's.
- **The console** says that the joint runs with its OWN gains, gives
  them, and names candidate A's figures they replace
  (`These gains were set for this run with --gains: Kd 0.125 Nm s/rad in
  place of candidate A's Kd 0.25 Nm s/rad.`). It claims nothing about how
  fast the joint returns with them. A run without the option prints
  what it printed before.

**One wording fixed with it.** The step's instructions said that a
step which does not start is pushed with the cap. They now give the
gain times the step when that is less: 0.7 Nm for the pan's and the
twist's 5 degrees at 8 Nm/rad, where the text said 1.0 Nm (the
sheet of sitting 14 had to say so beside the console).

**The bounds** (inclusive) are bounds of the option, a safety gate on
what a run may be given; they are not recommendations. Every row of the
table lies inside them. They live in `arm_pd::kGainLimits` beside the
table, and the checker carries a copy. **They do not make a
combination safe to run:** in the reviewer's simulation the tilt's 10
degree step with `kp=40,kd=0.05,cap=3` from the loaded posture reaches
the speed stop 95 ms after the step (2.6 rad/s over 50 ms when I ran
it). A powered run uses only the combinations a reviewed run sheet
names.

| Joints | `kp` [Nm/rad] | `kd` [Nm s/rad] | `cap` [Nm] | `ff_friction` [Nm] | `effort` [Nm] |
|---|---|---|---|---|---|
| Pan, tilt, twist, elbow | 1 to 40 | 0.05 to 1.0 | 0.1 to 3.0 | 0 to 1.0 | at most 4.0, at least the cap |
| Forearm, flex, wrist | 1 to 20 | 0.05 to 0.5 | 0.1 to 1.0 | 0 to 0.2 | at most 1.5, at least the cap |

**The log and the tools.**

- **`# pd:`** keeps `level=A`, carries the values in force as `kp`, `kd`
  and `cap_nm`, and ends with `gains=own` (after `ref_grid_rad` when
  both are there). A track's `# track:` line carries the friction level
  and the effort limit in force. Without the option the log is as
  before.
- **`check_float_log.py --pd`** checks a log without `gains=own` as
  before. With it, the log must be at `level=A`, every value within the
  bounds above, a track's effort limit at least its cap, and at least
  one value different from the table's; the replays then use the
  header's values. The verdict says so:
  `with its own gains (kp=12 kd=0.3 cap_nm=1.5; candidate A: kp=8
  kd=0.25 cap_nm=1)`.
- **`pd_step.py`** gives such a log no verdict on any joint (NONE, exit
  status 4) and says why: C1 to C4's figures were chosen for candidate
  A's gains. It prints the measures. `pd_osc.py`, `pd_track.py` and
  `pd_phases.py` read the log unchanged.

**Tests.** Twelve unit cases on the list's parser (each key alone,
several keys, each of its refusals, the inclusive bounds on the tilt and
the wrist, the nine-digit rounding, the console's words). On the
emulator: the elbow's step with both other options and
`kp=12,kd=0.3,cap=1.5` (the feedback reaching 1.5 Nm and no more), the
pan's hold with `kd=0.125` and the hysteresis, and the pan's track with
`kp=16,cap=2,ff_friction=0.4,effort=3`, each through the console, the
header, the checker, `pd_phases.py`, and `pd_step.py`, `pd_hold.py` or
`pd_track.py`. Six tampered copies are refused, each for its own reason
(the key removed, the key added to a run with the table's figures, a
value beyond the bounds, a track's effort limit below its cap, the key
not last, the key on a gain level's log), and every command-line
refusal is checked before the bus, with two valid commands reaching the
port. The tools' regressions cover such logs.

### Sitting 15: the pan with half the damping, and the tilt's lift under load with a 1.5 Nm cap (2026-12-08)

Eleven powered runs with `x7_pd --level A --gains` on the operator's
build of `9c2631e`, holds and steps only, after two torque-off probes.
Logs in `~/rtctrl-hw/near1k-s15-20261208/`. The run sheet named six
commands; the reviewer read it in four versions and cleared the pan's
three and the tilt's first (T5), with the two stronger tilt rungs (T6,
T7) only after a tilt that stood through the rung before. Three of the
six commands were run (the pan's hold and positive step with `kd=0.125`,
the tilt's lifting step with `kp=10,cap=1.5`), several times each; the
pan's negative step, T6 and T7 were not run.

**The pan: half the damping is no remedy for the swing at rest.** All
runs with `--gains kd=0.125 --velocity-hysteresis`, released with the
upper arm 46 to 56 degrees back and the elbow at 98 to 113 degrees.

| Log | The hold before any step | The step | After the step |
|---|---|---|---|
| `p5k-hold.csv` | swings over 3 to 4 counts for seconds 1 to 5 (ripple 16 to 18 mNm), then quiet for 18 s | none | |
| `p6k-step-pos.csv` | swings for the whole 30 s (ripple about 20 mNm) | not taken (the pan was not within one count for the 0.5 s before) | |
| `p5k-hold-2.csv` | quiet, 16.6 s | none | |
| `p5k-hold-3.csv` | quiet, 16 s | none | |
| `p6k-step-pos-2.csv` | quiet after the first second | 1.86 deg too far, 1.20 rad/s over 50 ms | swings about 7 s, then a one-count flicker |
| `p6k-step-pos-3.csv` | quiet | 2.03 deg too far, 1.14 rad/s | swings about 6 s, then quiet |

- **The swing is intermittent with either damping.** With the full
  damping (sitting 14) the holds before a step were quiet in three runs
  and swung in one, and the swing after both steps lasted to the run's
  end (13 s and 8 s). With half the damping it appeared in two of six
  holds and after both steps, where it stopped by itself.
- **Where it swings it is a little larger:** the reading's deviation
  about its mean is 0.9 to 1.0 count RMS against 0.8 in sitting 14's
  two steps, at 4.5 to 5.7 Hz against 5.8 to 6.2 Hz. The damping part
  of the feedback is halved (7 to 10 mNm RMS against 16 to 19), the
  proportional part is 10 to 15 mNm against 11 to 12.
- **The step's transient** is about twice the full damping's (0.89 deg
  and 0.92 rad/s in `p2h-step-pos.csv`) and less than the simulation's
  2.7 to 3.3 degrees and 1.1 to 1.4 rad/s for those postures.
- **The floating upper-arm twist moves with the swing.** Over the ten
  pan logs with the hysteresis of this sitting and sitting 14, second
  by second and without the steps' transients: in the 90 seconds in
  which the pan swings the twist's reading travels over 2 counts or
  more in every one and over 3 or more in 68 (2 to 8 counts); in the 95
  quiet seconds it travels over 1 count in 65, over 2 in 29 and over 3
  in one. This is an association: the logs do not say whether the twist
  drives the swing or is shaken by it (`runs/twist-association.txt`,
  with `twist_with_pan.py` and `hold_cmp.py`, in
  `~/rtctrl-dev-scratch/s15-20261208/`).

**The tilt with a 1.5 Nm cap: the step lifted with the cap at 0.67,
0.77 and 0.82 of the gravity term; at 0.60 the tilt moved five counts
and stood.** All runs with `--gains kp=10,cap=1.5
--velocity-hysteresis --rest-on-grid --step positive`, a 10 degree step
toward upright from a forward lean. The gravity term is the request
minus the feedback over the last second before the step.

| Log | Forward lean, elbow | Gravity term | Cap as a share of it | What the tilt did |
|---|---|---|---|---|
| `t5-lift-cap15-3.csv` | 38.1 deg, 84 deg | 2.51 Nm | 0.60 | crept 5 counts in 0.1 s, then stood 9.9 s with the feedback at the cap |
| `t4h-track.csv` (sitting 14) | 15.4 deg, 88 deg | 1.87 Nm | 0.65 (1.21 Nm asked) | stood |
| `t5-lift-cap15-2.csv` | 28.8 deg, 89 deg | 2.25 Nm | 0.67 | lifted 6.94 deg in 0.46 s (0.46 rad/s), stood 3.12 deg short against 0.54 Nm for 7.7 s |
| `t5-lift-cap15-5.csv` | 23.9 deg, 104 deg | 1.95 Nm | 0.77 | lifted 9.40 deg (0.74 rad/s), stood 0.71 deg short against 0.12 Nm |
| `t5-lift-cap15-4.csv` | 21.6 deg, 108 deg | 1.82 Nm | 0.82 | lifted 9.49 deg (0.68 rad/s), stood 0.55 deg short against 0.10 Nm |

- **The tilt started within about 20 ms** of the step in each lift and
  never passed its reference. Its fastest 50 ms mean, 0.46 to 0.74
  rad/s, is half of what the simulation gave for a joint that lets go
  (1.3 to 1.4 rad/s) and below its case of a joint that slides with
  half of what held it (0.9 to 1.0).
- **A tilt that has stopped short does not start again** with 0.54 Nm
  (0.27 of the gravity term there) nor with 0.10 to 0.12 Nm.
- **What the table is and is not.** Five runs at five loads. The three
  steps with the cap at 0.67, 0.77 and 0.82 of the gravity term passed
  the sheet's five degree criterion for a lift. At 0.60 the tilt moved
  five counts and then stood with the goal and the present current both
  at 413 counts; the check leaves that run `AMBIGUOUS`, rightly.
  `t4h-track.csv` is a different command: a track whose push grew
  slowly to 1.21 Nm, not a step at the cap. The runs give no general
  breakaway ratio: no load was repeated, and they do not separate
  friction from an error of the model's gravity term.
- **The sitting's first T5 was released leaning back** (`t5-lift-cap15.csv`:
  43.7 degrees back, gravity term -0.51 Nm), so its positive step went
  with gravity: 13.8 degrees at 1.29 rad/s, at rest 3.34 degrees past
  its reference against 0.58 Nm of feedback pulling it back up (0.53 of
  the 1.09 Nm gravity term there) for 9.5 s. It is no lift; it is one
  more stand against a lifting push.

**The check of a tilt run, and its gap.** The run sheet's three answers
(`STALL`, `LIFT`, `AMBIGUOUS`) are computed by `tilt_rung.py` in
`~/rtctrl-dev-scratch/s15-20261208/`, which the reviewer read twice
before the sitting. It answered `LIFT` for the run released leaning
back, because it did not test that the step works against gravity. It
printed the gravity term, the run was read as no lift at once, and the
gap could not have allowed a stronger run (a step with gravity cannot
give `STALL`). The test was added after the sitting (a gravity term at
the step that is not positive is `AMBIGUOUS`), with two self-tests; its
23 self-tests pass, and it now answers `AMBIGUOUS`, `LIFT`, `AMBIGUOUS`,
`LIFT`, `LIFT` for the five tilt logs in the order they were run. The
reviewer then found that a gravity term of exactly zero made the script
fail while printing the cap's share of it; it now prints that the share
is not available and keeps its answer (25 self-tests pass).

**Events.**

- **`probe1` lost two reads** (timeouts 15.5 s and 19.7 s into the run,
  largest period 5.0 ms). The developer's self-tests of `tilt_rung.py`
  were running on the host in those seconds, started without knowing
  that the probe had begun. `probe2`, on a host left alone, is clean
  (60,000 cycles, largest period 2.0 ms), and the powered runs followed
  it.
- **`p5k-hold-2.csv` was ended by the arm's feedback-gap stop** 16.6 s
  after the release: the loop did not start its next read for 19.6 ms
  after a write. No bus read timed out, nothing else was running on the
  host on the developer's side, and the cause is not known. The sheet
  asks for a clean probe after a failed read; none was run, and the
  five runs after it have no failed read and no feedback interval over
  1.6 ms.
- **`t5-lift-cap15-4.csv` was ended by the motion stop** 7.05 s after
  the step: after the lift the floating upper-arm twist rolled 18.7
  degrees within 2 s and the floating forearm twist (servo ID 6) went
  on at about 4.6 degrees a second until it was 30.1 degrees from its
  release reading. The stop is armed on every joint in holds and steps
  and acted as designed.
- **The runs after the first six** (`p5k-hold-2.csv` on) were repeats
  at the owner's wish, at the same gains under new log names, and were
  made in a row; their logs were read together afterwards.

The owner closed the sitting. It is archived as `near1k-s15-20261208/`
with its inventory (see the [data archive](data-archive.md)).
He wants to go on to the two stronger rungs; the sheet allows them only
after a tilt that stood, so that question goes to the reviewer first.

**Corrected after the reviewer's reading (2026-12-08).** He verified the
archive's 15 checksums and its inventory hash, ran the checker again on
the 11 powered logs and reproduced the five tilt answers. Two passages
of this section were changed in place:

- **The count.** The section said thirteen powered runs. There were
  eleven; the two probes are torque-off runs of `x7_bus_timing`. The
  [data archive](data-archive.md)'s section had the same
  error.
- **The tilt's heading and the reading of its table.** They said that
  the lift starts once the cap is about two thirds of the gravity term.
  That is more than five runs at five loads can carry; the text now
  gives the observations only.

**The twist at the swing's frequency** (measured after the sitting,
`runs/pan-twist-phase.txt`): in five swinging stretches of this sitting
and sitting 14 the floating upper-arm twist's reading has a line at the
pan's swing frequency of 0.14 to 0.23 count against the pan's 0.40 to
1.01, 5 to 26 degrees behind the pan. The tilt, the elbow and the
forearm twist have none (0.02 count or less).

### `x7_pd --lift-only`: the tilt's step is taken only against gravity (2026-12-08)

The reviewer read sitting 15 and supports the two stronger tilt settings
as a new experiment (how well the tilt completes a loaded step), on
three conditions: the program verifies the load's direction before the
step, the sheet checks the forearm's marks again, and what the second
run is for is fixed in advance. This section records the first.

**The reason.** Sitting 15's first tilt run was released leaning back
(+43.7 degrees, gravity term -0.51 Nm), so its positive step went with
gravity and the arm dropped 13.8 degrees at 1.29 rad/s. For the two
stronger settings the simulation gives up to 1.75 and 1.72 rad/s for
that case. A check by feel was all that prevented it.

**The option.** `x7_pd --joint tilt --step positive|negative
--lift-only` takes the step only when it lifts the arm against gravity:
a positive step needs a negative reading of the tilt and a positive
gravity term on it, a negative step the mirror image, both strictly.
Otherwise the step is refused as it is for want of room (`move_refused=1`,
no step, the tilt holds), and one console line gives the reading, the
gravity term and the reason. Offered on the tilt's step only; every
other use is refused before any bus contact. The log's `# pd:` line
carries `lift_only=1`, and `check_float_log.py --pd` recomputes the
condition at the engaging row for a step that was set.

**When it decides.** At the engagement (the operator's first ENTER),
with the anchor's reading and the gravity term of that update, where
the room check decides; the step follows 8 s later. The step's own rest
check keeps the tilt within one count of the anchor until then. The
gravity term can change if a floating joint moves in those 8 s; in
sitting 15's five tilt logs it changed by at most 0.006 Nm
(`~/rtctrl-dev-scratch/s15-20261208/runs/engage-vs-step.txt`). As first
committed (`a0ff6bb`) the program did not check it again at the step;
it does since `26d7a95` (below).

**Verified offline with sitting 15's release postures.**

| Posture | On the arm | Result |
|---|---|---|
| First tilt run, leaning back | +43.68 deg, -0.512 Nm | unit test: not a lift. Emulator, the whole arm placed there: refused, the console prints `+43.7 degrees` and `-0.51 Nm` |
| Second, forward | -28.83 deg, +2.251 Nm | unit test: a lift. Emulator: step set and taken, the checker finds +2.2511 Nm at the engaging row |
| Third to fifth, forward | -38.06, -21.6, -23.9 deg; +2.51, +1.82, +1.95 Nm | unit test: lifts |

The emulated arm does not move under gravity: these runs test the
decision and its texts, not the motion. The negative step's texts are
covered by the unit test of the condition only.

**The second run's purpose** (the owner, 2026-12-08): the lowest of the
two settings that completes the step. A step counts as complete when,
over the rows from 2 s to 4 s after it, the tilt is at rest (its
reading within 2 counts) and the mean of reading minus reference is
within 1 degree of zero. The 2.5 Nm setting is run only if the 2.0 Nm
setting falls short (`~/rtctrl-dev-scratch/s16/tilt_complete.py`).
Nothing has run on the arm.

**The lift decided again at the step's time (the reviewer's reading of
the option, 2026-12-08).** He held the two runs for one more change:
the check at the engagement is 8 s too early to guarantee the step's
direction. A floating joint can change the tilt's gravity term in
between, and the tilt itself can move one count (from one count forward
of zero to zero) inside the rest band. Since `26d7a95`:

- **`JointPd` decides the lift again** in the update that would take the
  step, after the rest check, on that update's reading and gravity term.
  A step that would not lift is dropped for good, the reference stays at
  the anchor (`move_refused=3`), and one console line gives both values.
  The early refusal stays. There is one implementation of the predicate
  (`rtctrl::arm::stepIsLift`).
- **The log records what both decisions were made on,** at full
  precision, in a `# pd_lift:` line after `# pd_summary:`. The checker
  recomputes both decisions from it and ties each value to its row
  within the row's print rounding. Before, the checker rebuilt the
  gravity term from four-decimal columns and could disagree with the
  program within 5e-5 Nm of zero.
- **Two emulator runs pass the engagement and fail at the step's time:**
  the tilt moved by one count to zero (reading 0, gravity term +1.27
  Nm), and the floating upper-arm twist turned 20 degrees with the tilt
  at rest (the gravity term from +0.23 to -0.21 Nm). In both the
  reference never leaves the anchor.

**The speed veto on the second run** was also corrected at his finding.
`tilt_complete.py` had measured speed over 50 rows (60 ms at 1.2 ms a
row: 1.67 rad/s read as 1.41) and only after the step. It now uses the
program's own largest speed of every arm joint from the engagement on
(the log's `max_speed_rad_s`) and computes its own over a window of 50
ms by the rows' times.

### Sitting 16: the tilt's lifting step with a 2.0 Nm cap, three times (2026-12-09)

Three powered runs of one command on the operator's build of `26d7a95`,
after one torque-off probe (60,002 cycles, largest period 1.300 ms, no
failed read or write). Logs in `~/rtctrl-hw/near1k-s16-20261209/`. The
first bus scan of the sitting found no servo; the second found all
eight.

```text
x7_pd --loop reply --joint tilt --level A --gains kp=12,cap=2 --velocity-hysteresis --rest-on-grid --step positive --lift-only
```

The reviewer cleared this run (T6) under the sheet's fourth version,
with the stronger setting (T7, `kp=15,kd=0.5,cap=2.5`) only after a T6
that the completion rule calls `SHORT`. T7 was not run.

| Log | Lean and elbow at the release | Gravity term | The lift | At rest | Largest speed over 50 ms | Rule |
|---|---|---|---|---|---|---|
| `t6-lift-cap20.csv` | 24.7 deg forward, 114 deg | +1.77 Nm | peak after 0.33 s, 2.38 deg past the reference; the cap on 15 rows | 1.76 deg past, against -0.37 Nm | 1.07 rad/s | `UNDECIDED` (past) |
| `t6-lift-cap20-2.csv` | 22.0 deg forward, 110 deg | +1.79 Nm | peak after 0.31 s, 1.93 deg past; the cap on 14 rows | 1.57 deg past, against -0.33 Nm | 1.01 rad/s | `UNDECIDED` (past) |
| `t6-lift-cap20-3.csv` | 40.1 deg forward, 86 deg | +2.52 Nm | no overshoot, at its resting place after 0.39 s; the cap on 31 rows | 0.79 deg short, with +0.17 Nm | 0.67 rad/s | `UNDECIDED` (reading spans 3 counts) |

All three logs pass `check_float_log.py --pd`; no run has a failed read
or write, a limiter row or a motion stop. One feedback interval of the
first run was 2.74 ms; the others stay under 1.2 ms.

**The two repeats were not in the sheet.** The sheet repeats T6 only
after a refused step. The owner and the developer decided both repeats
between the runs, each after the log check:

- **After the first run:** the floating forearm twist (servo ID 6) was
  still rolling at the release, against the sheet, which asks for an
  arm at rest (26 degrees in all at about 5 degrees a second: 14 before
  the release and 11.6 after it, at rest about 4 s before the step),
  and the lean was 24.7 degrees where the sheet asks for 30 to 40.
- **After the second:** every joint was still at the release, but the
  lean was 22.0 degrees. Between `READY` and the release the tilt had
  come up in the operator's hand, by 8.8 degrees in the first run and by
  4.1 in the second: the float carries the arm's weight from `READY` on.
- **The third run** was released at 40.1 degrees.

**The lift check took the step in all three.** Each `# pd_lift:` line
has a lift at the engagement and at the step's time. The gravity term
changed by at most 0.0012 Nm in the 8 s between, and the reading not at
all.

**What the three runs say about the setting.**

- **Under the heavy load it has enough push and stops well.** From 40.1
  degrees (gravity term 2.52 Nm) the tilt lifts 9.2 degrees without
  overshoot and rests 0.79 degree short. With `kp=10,cap=1.5` the same
  step from 38.1 degrees (2.51 Nm) stood at the cap in sitting 15.
- **Under the lighter load it stops in the wrong place.** From 22 to 25
  degrees (1.77 to 1.79 Nm) it passes its reference by 1.9 to 2.4
  degrees and friction holds it 1.6 to 1.8 degrees past, against a
  returning feedback of 0.33 to 0.37 Nm. With `kp=10,cap=1.5` the step
  from 22 and 24 degrees (1.82 and 1.95 Nm) ended 0.55 and 0.71 degree
  short in sitting 15.
- **The runs do not separate the gain from the cap:** both differ from
  sitting 15's setting.
- **The floating upper-arm twist (servo ID 4) rolled after the two fast
  lifts,** by 18.4 and 9.9 degrees over 1.5 to 2 s, and by 0.7 degree
  after the slow one.

**The third run's `UNDECIDED` comes from the encoder, not from a
motion.** The rule calls the tilt at rest when its reading spans at
most 2 counts from 2 s to 4 s after the step. There it reads one count
on 1,993 of 2,001 rows, two counts lower on 5 single rows and one count
higher on 3 single rows. The count between is never read in the whole
run, although the lift passed it at about 140 counts a second (7 rows on
the count below, then the count above). The same single rows
raise `pd_osc.py`'s `swinging-at-rest` flag (2 reversals in one
second).

**Counts that are never read.** Counted in six logs of sittings 14
and 16: a count is listed when it has no row although each neighbour
has five or more.

| Joint | Log | Counts in the range | Never read (counts from the zero) |
|---|---|---|---|
| Shoulder pan (ID 2) | `p4h-track.csv` | 1,377 | 160, 224, 288, 352, 416, 480, 544, 656, 688, 928 |
| Shoulder pan | `t6-lift-cap20-2.csv` | 15 | 32 |
| Shoulder tilt (ID 3) | `t6-lift-cap20-2.csv` | 184 | -224 |
| Shoulder tilt | `t6-lift-cap20-3.csv` | 169 | -352 |
| Shoulder tilt | `t4h-track.csv`, `t6-lift-cap20.csv` | 255, 242 | none |
| Upper-arm twist (ID 4) | `u4h-track.csv` | 425 | -32 |
| Upper-arm twist | `t6-lift-cap20.csv` | 345 | 224, 352 |
| Forearm twist (ID 6) | `u4h-track.csv`, `t6-lift-cap20.csv` | 1,048, 305 | 96 in both |

- **Every one is a multiple of 16 counts from the zero,** and all but
  two are multiples of 32.
- **At such a place the reading steps by two counts,** so a joint
  resting beside it flickers over two counts where another flickers
  over one. In the second run the floating pan rested there (105 single
  rows two counts away).
- **The pan's swing at rest is not at such a place.** In the pan's 15
  holds and rests after a step of sittings 14 and 15, no stretch has a
  never-read count inside the range it reads, the eight that swing
  included (`~/rtctrl-dev-scratch/s16/missing_counts.py`, output in
  `runs/missing-counts.txt`).
- **Why these counts are skipped is not known.**

**The completion rule stays as it was for these runs.** Its answers
above are the rule's, unchanged. Its rest test counts a skipped count
as travel and has to be corrected before the rule is used again.

**The reviewer's reading of the sitting (2026-12-09).** He verified the
five checksums, reran the checker on the three powered logs and
reproduced the three `UNDECIDED` answers, and agrees with closing the
sitting without T7. What his reading corrected or added:

- **The window's rows.** The script anchors its window to the first row
  that carries the stepped reference (12.5176 s), which gives 2,001
  rows: 1,993 on the resting count, 5 two counts lower, 3 one count
  higher. The section first said 1,992 of 2,000 (a window from the
  scheduled step time); it is corrected in place. Every scored reading
  is between 0.97 and 0.70 degree short of the reference.
- **The forearm's roll in the first run.** 11.6 of its 26 degrees came
  after the release and before the step; the rest came before the
  release. The sheet asks for an arm at rest at the release, so the
  first run was not released as the sheet asks. Corrected in place.
- **The empty first scan was a stop condition of the sheet** ("the scan
  does not list all eight servos: stop"). The operator scanned again,
  found all eight, and the 60,002-cycle probe after it was clean; that
  documents the recovery, not the cause, which is unknown. The section
  had reported the scan without naming it a departure from the sheet.
- **The two repeats are exploratory.** Both earlier steps were taken
  and both scored `UNDECIDED`, where the sheet repeats only a refused
  step. The three runs are three observations at different release
  conditions, not one planned run and its repeats.
- **What the runs support:** studying the braking offline. The effects
  of damping, stiffness, torque cap and posture are unresolved.
- **The rest test** is to be revised for later use, with the three
  verdicts kept: distances stay in physical encoder counts (a jump
  across a skipped count is two counts), a persistence criterion says
  how long or how often an excursion must occur to count as motion, the
  raw span stays visible, and the new rule is tested against this tilt
  trace, the pan's sustained swings and a slow creep before it is
  adopted.

### A damping value per joint from the step logs, and a rest test that tolerates single rows (2026-12-09)

Offline work after sitting 16; nothing ran on the arm. Scripts and
outputs in `~/rtctrl-dev-scratch/damping/` and `~/rtctrl-dev-scratch/s17/`.

**Inertia and opposing torque from the step logs** (`identify.py`).
From the row where the joint first moves to its largest excursion, the
logged PD torque and the reading are fitted to a joint with an inertia
`J` and a constant opposing torque `F`, by least squares on the twice
integrated torque (no derivative of the reading is taken). The applied
torque is taken as the commanded one; the floating neighbours' reaction
and the loop's delay are not modelled.

| Joint | Logs | `J` [kg m^2] | `F` [Nm] | `F / kp` now | Critical `kd` at the logs' `kp` |
|---|---|---|---|---|---|
| Shoulder pan | 4 | 0.009 to 0.012 | 0.07 to 0.10 | 0.5 to 0.7 deg | 0.52 to 0.63 |
| Shoulder tilt | 9 | 0.08 to 0.18 (0.26 in one run from near upright) | 0.29 to 1.05; in the six lifts 0.33 to 0.47 of the gravity term | 2.8 to 4.7 deg at `kp=12` | 1.7 to 2.9 |
| Upper-arm twist | 2 | 0.008 and 0.026 | 0.11 and 0.17 | 0.8 to 1.2 deg | 0.51 and 0.91 |
| Elbow | 2 | 0.021 and 0.036 | 0.32 and 0.41 | 2.3 to 3.0 deg | 0.82 and 1.08 |
| Forearm twist | 2 | about 0.001 to 0.002 | about 0.03 or less | | 0.12 to 0.19 |
| Wrist flex, wrist rotation | 4 | not identified (slow, friction-led moves) | 0.02 to 0.08 | | |

A fit with a viscous term as well does not separate it from the inertia
(the two trade against each other from log to log); the table is the
fit without it.

**A one-joint model with the controller's law** (`onejoint.py`): that
inertia, Coulomb friction `F` in motion and at rest, the reading on the
encoder's grid, the velocity estimate with its low-pass and hysteresis,
the cap, 1.5 ms from a reading to its torque.

| Step | The arm | The model |
|---|---|---|
| Tilt, `kp=12,cap=2`, 24.7 deg lean | peak 2.38 deg past at 0.33 s, at rest 1.76 past, 1.07 rad/s | peak 2.37 past at 0.28 s, stays there, 1.16 rad/s |
| Tilt, `kp=12,cap=2`, 22.0 deg | 1.93 past at 0.31 s, at rest 1.57 past, 1.01 rad/s | 1.93 past, stays, 1.12 rad/s |
| Tilt, `kp=12,cap=2`, 40.1 deg | 0.79 short, 0.67 rad/s | 0.62 short, 0.68 rad/s |
| Tilt, `kp=10,cap=1.5`, 28.8 deg | 3.12 short, 0.46 rad/s | 3.08 short, 0.45 rad/s |
| Tilt, `kp=10,cap=1.5`, 23.9 deg | 0.71 short, 0.74 rad/s | 0.62 short, 0.68 rad/s |
| Elbow, positive | 1.43 past, at rest 1.34 past, 1.29 rad/s | 1.32 past, stays, 1.41 rad/s |
| Pan, `kd=0.25` | 0.89 past at 0.15 s, 0.92 rad/s | 0.26 past at 0.10 s, 1.27 rad/s |
| Pan, `kd=0.125` | 1.86 past at 0.16 s, 1.20 rad/s | 1.76 past at 0.12 s, 1.43 rad/s |
| Twist, positive | 1.49 past at 0.24 s, 0.74 rad/s | 0.97 past at 0.17 s, 0.90 rad/s |

- **The tilt and the elbow are reproduced** (each from its own log's
  `J` and `F`, so this checks the model's form, not a prediction).
- **The pan and the twist are not:** the model is faster and passes its
  place by less at the present damping. Something it lacks acts there.

**What the model says about damping.**

- **With a plain PD a joint can rest anywhere within `F / kp` of its
  reference.** Damping moves the place inside that band where it stops:
  too little and it stops past, more and it stops short.
- **On the tilt at `kp=12,cap=2` no damping puts both loads within one
  degree:** `kd=0.5` gives 0.8 degree past from the shallow lean and
  1.6 short from the deep one. `kp=15,kd=0.75,cap=2.5` gives 0.7 past
  and 0.8 short.
- **The model's choices:** `kd=0.375` on the pan, the twist and the
  elbow (a lower bound on the pan and the twist, where the model shows
  too little overshoot), `kd=0.5` on the tilt at `kp=12`, `kd=0.75` at
  `kp=15`; the three small joints keep 0.25, which is at or above their
  critical value.
- **Accuracy at rest needs a narrower band,** by more gain or by a
  friction feedforward that follows the tilt's load, not by damping.

**The rest test revised for later runs** (the reviewer's reading of
sitting 16; `~/rtctrl-dev-scratch/s17/step_assess.py`). In physical
encoder counts: the raw span is always printed; the rest band is the 2
count wide range that holds the most rows; the joint is at rest when no
excursion outside the band lasts 3 or more consecutive rows and the
rows outside it are at most 1 percent of the window. With no excursion
it is the earlier test. Sixteen traces test it
(`runs/selftest-rest.txt`): the tilt's rest across the skipped count
(span 3, three single rows outside: at rest), the pan's sustained
swings (moving, 4 to 13 percent of the rows outside, runs of 10 to 35
rows), the pan's quiet holds, slow creeps of 3 and 4 counts in 2 s
(moving), runs of 2 and of 3 rows, and single rows at 0.95 and 1.2
percent. Sitting 16's three answers stay as the earlier rule gave them.

**The pan refitted, and a model with gear play** (after the section
above was written; `~/rtctrl-dev-scratch/damping/`).

- **The pan's steps need a viscous friction, not a dry one.** One
  inertia of 0.018 kg m^2 with a viscous term of about 0.10 Nm s/rad
  and under 15 mNm of dry friction, fitted to the pan's four steps,
  gives 0.9 to 1.0 degree of overshoot at `kd=0.25` and 1.7 to 2.0 at
  0.125 (the arm: 0.89 and 0.98; 1.86 and 1.94), and 0.2 to 0.35 at
  0.375 (`pan-viscous-check.txt`). The table's pan row above (0.009 to
  0.012 kg m^2, 0.07 to 0.10 Nm) is the dry-friction fit, which is
  wrong for the pan. The twist's row may have the same fault.
- **Play in the gears can produce the pan's swing at rest.** A model
  with a motor side and an arm side coupled through a gap, the encoder
  on the arm side (`gearplay.py`), searched over 6,000 parameter sets:
  16 sets reproduce both the four steps and the swing's figures (0.8
  count rms, 5 Hz, 22 mNm of ripple at `kd=0.25`). They share a gap of
  1.4 to 3.5 counts, under 6 mNm of constant friction on the motor side
  and none on the arm side. One inertia without play never swings, nor
  does the same model with the encoder on the motor side. Whether the
  pan is like those 16 sets is not known.
- **In those sets more damping does not stop the swing** (at 0.375 and
  at 0.5 the median set swings in every second and none is quiet, with
  33 and 47 mNm of ripple against 22), and less damping makes it
  larger.
- **A dead zone on the position error** of 1 or 2 counts makes the
  swing rarer and smaller, removes it in 3 or 4 of the 16 sets, and
  costs a rest band of its own width. It is not proposed.
- **Not in the model:** the swing's mean offset from the reference (0.1
  to 0.6 count on the arm), and its stopping by itself.

**After the reviewer's reading of the first sheet** (2026-12-09; nothing
ran on the arm).

- **The rest test's tie.** The first version took the lower of two
  equally populated rest bands. The reviewer's trace (2,000 rows on one
  count, three consecutive rows one count below, three single rows two
  counts above) was at rest, and its mirror image moving. Now every
  band that holds the most rows is judged by itself: all at rest is at
  rest, all moving is moving, a disagreement is `UNDECIDED` and pauses.
  Twenty traces, each also negated, give the same answer both ways
  (`~/rtctrl-dev-scratch/s17/runs/selftest-rest-v2.txt`); the eighteen
  earlier step logs keep their answers.
- **A swing within 2 counts is not flagged by anything:** it is at rest
  by this test, and `pd_osc.py` counts only turns of 3 counts or more
  (an earlier sentence of mine said it would catch such a swing).
- **The whole arm as rigid bodies, nearly free** (0.04 Nm static, 0.02
  sliding, rotor 0.0075 kg m^2), at the logged release postures, 50 ms
  mean speeds: the tilt with `kp=12,kd=0.5,cap=2` 1.63 rad/s at sitting
  16's first posture, 1.56 at its second, 1.35 at its third; with
  `kp=15,kd=0.75,cap=2.5` 1.63, 1.56 and 1.38; the elbow with
  `kd=0.375` 1.63; the pan 0.95; the twist 0.80. The same simulation at
  the settings the arm has run gives 1.90 where the arm did 1.07 (the
  tilt), 1.87 where it did 1.29 (the elbow), 1.10 where it did 0.92
  (the pan).
- **The stepped joint alone on a springy gear train, without friction**
  (32 stiffer cases a joint), quiet cases with the earlier damping and
  with the proposed one: pan 32 and 26, twist 25 and 16, elbow 28 and
  18; tilt 13 with sitting 16's setting, 22 with `kd=0.5`, 9 with
  `kp=15,kd=0.75,cap=2.5`. The rest reach the 2 rad/s stop or keep
  swinging. The screen fails settings the arm has run without trouble
  (sitting 16's tilt in 19 of 32), so it is pessimistic, but in it
  more damping is worse on the pan, the twist and the elbow: the
  damping term can feed a swing of the joint against its motor. Outputs
  in `~/rtctrl-dev-scratch/s17/sim/`.
- **A smaller first step for the twist and the elbow** (the reviewer's
  reply to the second sheet, replayed here). Quiet cases of 32 in the
  springy screen with `kd=0.25`, `0.3125` and `0.375`: pan 32, 28, 26;
  twist 25, 21, 16; elbow 28, 25, 18. The whole arm nearly free at
  `kd=0.3125`: pan 1.01 rad/s, twist 0.89, elbow 1.72 (1.63 at 0.375,
  1.87 at 0.25). The one-joint model at `kd=0.3125`: the twist 0.6
  degree past in one direction and 1.0 short in the other, the elbow
  the same two figures. The third sheet takes `kd=0.3125` on the twist
  and the elbow and keeps 0.375 on the pan and `kp=12,kd=0.5,cap=2` on
  the tilt.

### Sitting 17: one step per large joint with more damping (2026-12-09)

Eight powered runs after one clean torque-off probe, on the operator's
build of `26d7a95`, by the third version of the sitting's sheet (the
reviewer's reading of each version is in the section above). One joint
under the PD, six floating; every run ended by the operator; no failed
bus read, no write failure, no motion stop, 1000.03 Hz in every run;
the operator reported nothing unusual besides the pan's swing after
D1 and D2. Each log passes `check_float_log.py --pd`. Raw logs are in
the private archive (`near1k-s17-20261209/`).

| Run | Setting | Release | Largest excursion | At rest, 2 to 4 s after the step | Fastest | Earlier, with `kd=0.25` |
|---|---|---|---|---|---|---|
| D1, pan +5 deg | `kd=0.375` | back lean 51 deg | 0.19 deg past at 0.17 s | swinging: span 3 counts, 47 of 2,000 rows outside the rest band, mean -0.05 deg | 0.77 rad/s | 0.89 past; 127 rows outside; 0.92 rad/s |
| D2, pan -5 deg | `kd=0.375` | 52 deg | 0.54 past at 0.17 s | a weak swing: 21 of 2,001 rows outside (1.05 %, longest run 2), mean +0.01 | 0.89 | 0.98 past; 59 rows outside; 0.92 |
| D3, twist +5 deg | `kd=0.3125` | 49 deg | 1.05 past at 0.21 s | at rest, 0.28 short, 0.040 Nm | 0.77 | 1.49 past; 0.08 short; 0.74 |
| D4, twist -5 deg | `kd=0.3125` | 43 deg | 0.53 past at 0.22 s | at rest, 0.11 short | 0.71 | 0.97 past; 0.45 short; 0.80 |
| D5, elbow +10 deg | `kd=0.3125` | 50 deg, elbow 100 | 1.34 past at 0.25 s | at rest, 1.24 past, -0.173 Nm | 1.20 | 1.43 past; 1.34 past; 1.29 |
| D6, elbow -10 deg | `kd=0.3125` | 44 deg, elbow 102 | none: 1.04 short at 0.17 s | at rest, 1.12 short, -0.157 Nm | 1.26 | none; 0.17 short; 1.35 |
| D7, tilt lift | `kp=12,kd=0.5,cap=2` | 15.7 deg forward, elbow 132, gravity term 1.26 Nm | 1.32 past at 0.29 s | at rest, 0.99 past, -0.208 Nm | 1.11 | sitting 16 at 1.77 and 1.79 Nm: 2.37 and 1.93 past, at rest 1.76 and 1.57 past, 1.07 and 1.01 |
| D8, tilt lift | `kp=12,kd=0.5,cap=2` | 45.2 deg forward, elbow 82, 2.67 Nm | none: lifts 7.2 deg | at rest, 2.90 short, +0.607 Nm | 0.52 | sitting 16 at 2.52 Nm: at rest 0.79 short, 0.67 |

**Pan (`kd=0.375`).**

- **The overshoot falls to a fifth and a half** of what it was (0.19
  and 0.54 degree against 0.89 and 0.98), at a little less speed.
- **The swing is not cured, as the gear-play model said.** Quiet before
  both steps; after D1 the known swing (ripple 29 to 35 mNm rms,
  steady, 5 to 13 turns a second), after D2 a weaker one (12 to 17 mNm,
  0 to 3 turns a second). The model had given 0.27 degree of overshoot
  and 33 mNm of ripple for this damping.
- **The rest test answers `MOVING` for both,** for D2 by one row over
  the 1 percent limit; the limit was left as it is.

**Twist (`kd=0.3125`).** Less overshoot in both directions (1.05 and
0.53 degree against 1.49 and 0.97), at rest without a swing within 0.3
degree. The one-joint model had given 0.6 degree past with the logged
friction and 1.05 with half of it.

**Elbow (`kd=0.3125`): no clear gain.**

- **Both runs rest on the positive side of their reference** in the
  joint's coordinate: D5 1.24 degree past a positive step, D6 1.12
  short of a negative one, with -0.173 and -0.157 Nm from the PD. That
  is a bias in one direction, not a band on either side.
- **With `kd=0.25` the two rests were on the same side** (1.34 and 0.17
  degree), so D5 gained 0.10 degree and D6's error grew from 0.17 to
  1.12.
- **What sets the bias is not identified** by these runs.

**Tilt (`kp=12,kd=0.5,cap=2`): not established as the candidate.**

- **The sheet's rule:** both runs finish cleanly and pass the run
  checks; the loads are 1.41 Nm apart; D7 meets the mark (at rest
  within 1 degree) at +0.99 degree, D8 misses it at -2.90.
- **The miss is established more firmly than its cause.** In D8 the
  tilt stayed at rest with +0.607 Nm of feedback from the PD. Friction
  and an error of the gravity term can both be in that balance; the run
  does not separate them.
- **The runs do not isolate the doubled damping's effect:** D7 was
  lighter than the earlier shallow lifts (1.26 Nm against 1.77 and
  1.79) and D8 heavier than the earlier deep one (2.67 against 2.52).
  The lighter lift passed by less (1.32 degree against 1.9 to 2.4), the
  heavier one stopped further short (2.90 against 0.79).
- **The one-joint model's reading stays a hypothesis:** damping moves
  the stopping place inside a friction band and does not narrow it (it
  gave 0.8 past and 1.6 short). A friction feedforward that follows the
  load is a reasonable proposal to examine; these runs do not give its
  size.
- **The floating upper-arm twist rolled 24.8 degrees after D7's step,**
  25.4 degrees from its place at the release, which is what the
  program's 30 degree stop measures: 4.6 degrees were left. In D8 it
  did not move.

**Against the simulations.**

- **Elbow and tilt stayed well below the nearly free rigid arm's
  speeds:** 1.20 and 1.26 rad/s against 1.72; 1.11 against 1.63.
- **The pan's D2 came close:** 0.89 rad/s against 0.95 (D1: 0.77). The
  twist reached 0.77 and 0.71 against 0.89.
- **No run showed the springy screen's swing** or reached its stop.

**After the reviewer's reading** (2026-12-09). He ran the checker and
the assessment again on the eight logs, compared the ten files with the
manifest's checksums, and agrees with the gain decisions: `kd=0.375`
as the pan's candidate, `kd=0.3125` as the twist's, the elbow left at
`kd=0.25`, the tilt's setting not established. The elbow's and the
tilt's paragraphs and the comparison with the simulations above are as
corrected after his reading (the elbow's bias in one direction, the
tilt's cause left open, the twist's travel from the release, D8's speed
as the program measured it, the pan's speed against the simulation).

### The tilt's and the elbow's resistance follows the load: swings read from the logs (2026-12-09)

Offline only; nothing ran on the arm. After sitting 17 the reviewer
held that the tilt's miss under the heavier load is established and its
cause is not, and that the elbow rests on one side of its reference.
The earlier logs were read again for what resisted each motion.

**The method.** In every powered log with the tilt or the elbow under
the PD (sittings 10 to 17: steps and the taught motion), each swing
that starts and ends at rest was taken. Over such a swing the momentum
is zero at both ends, so the mean torque commanded beyond the gravity
term equals the mean torque that resisted: friction, plus whatever the
gravity term leaves uncovered. "Load" below is the gravity term over
the swing; "lifting" is a swing in the direction the gravity term
pushes. Swings of 2 degrees or more (`moves.py`, `fit.py` in
`~/rtctrl-dev-scratch/ffwd/`).

**The tilt.**

| Swing | Load [Nm] | Resistance [Nm] | Ratio | Mean speed [rad/s] |
|---|---|---|---|---|
| lift, T3g's return (sitting 14) | 0.13 | 0.09 | 0.70 | 0.17 |
| lift, T2g | 0.78 | 0.37 | 0.47 | 0.30 |
| lift, D7 (sitting 17) | 1.11 | 0.33 | 0.30 | 0.58 |
| lift, T6 first and second (sitting 16) | 1.62, 1.64 | 0.55, 0.59 | 0.34, 0.36 | 0.65, 0.60 |
| lift, T5 fourth and fifth (sitting 15) | 1.70, 1.84 | 0.78, 0.85 | 0.46, 0.46 | 0.45, 0.45 |
| lift, T5 second | 2.16 | 1.06 | 0.49 | 0.27 |
| lift, T6 third | 2.43 | 1.04 | 0.43 | 0.44 |
| lift, D8 | 2.61 | 1.16 | 0.44 | 0.34 |
| lower, T2g's return | 0.47 | 0.16 | 0.34 | 0.12 |
| lower, T5 first (leaning back) | 0.81 | 0.29 | 0.36 | 0.78 |
| lower, T4h's three slips | 1.47, 1.75, 1.97 | 0.42, 0.51, 0.58 | 0.29, 0.29, 0.29 | 0.30, 0.31, 0.26 |

- **Lifting:** resistance = 0.06 Nm + 0.40 load over 11 swings (with
  T3g's step across zero load: 0.24 Nm), residual 0.11 Nm rms. The
  slower lifts met more: a speed term takes the residual to 0.10 Nm.
- **Lowering:** 0.05 Nm + 0.27 load over 5 swings, residual 0.02 Nm;
  three of the five are one run.
- **Starting from rest, upward:** the tilt held against 1.21 Nm at a
  load of 1.87 Nm (T4h) and against 1.50 Nm at 2.51 Nm for 10 s (T5
  third); it moved under 1.50 Nm at 2.25 Nm, under 2.0 Nm at 2.67 Nm
  and under 1.0 Nm at 1.02 Nm. A line through these is about 0.10 Nm +
  0.61 load.
- **Downward:** onsets at 0.68, 0.84 and 0.94 Nm with loads of 1.29,
  1.63 and 1.87 Nm, and a hold against 0.93 Nm at 2.07 Nm (the section
  on sitting 14 read again): about 0.10 Nm + 0.45 load.

**The elbow.** Fifteen lifting and twelve lowering swings, loads from
0.14 to 1.21 Nm, most from the two runs of the taught motion.

- **Lifting:** resistance = 0.31 load (residual 0.05 Nm rms).
- **Lowering:** 0.05 Nm + 0.35 load (residual 0.03 Nm).
- **The 0.2 Nm level of the track's feedforward** is what the elbow
  met near 0.5 Nm of load, and about half of it at 1.2 Nm.

**What the swings show, and what they do not.**

- **Both joints resist in both directions by an amount that grows with
  the load.** A gravity term that is too large or too small helps one
  direction and hinders the other; it cannot give this.
- **The difference between the directions is not identified.** The
  tilt is harder to lift than to lower (0.40 against 0.27 of the load),
  the elbow slightly the reverse (0.31 against 0.35 to 0.40). An error
  of the gravity term of a few percent, a gear that resists driving
  more than being driven, or both give the same rows.
- **Load and posture change together** in these runs (the gravity term
  grows with the lean), so "follows the load" is the simplest reading
  of the rows, not a separated cause.
- **The elbow's rest on the positive side** in D5 and D6 fits its
  directions: lifting met about 0.1 Nm less than lowering at that load.

**One set of figures per joint against the thirteen steps.** A model
of one joint (`loadfriction.py`: the PD law as in the program, an
inertia from each log's first swing, friction and holding by the
figures above, nothing tuned per run):

| Run | Load at the step [Nm] | Arm: peak, at rest [deg] | Model: peak, at rest [deg] | Fastest, arm and model [rad/s] |
|---|---|---|---|---|
| T2g (tilt, kp 8, cap 1) | 1.02 | +2.37, +0.26 | +3.25, -0.26 | 0.64, 0.57 |
| T5 second (kp 10, cap 1.5) | 2.25 | -3.08, -3.12 | -1.67, -1.67 | 0.46, 0.53 |
| T5 fourth | 1.82 | -0.53, -0.55 | -0.09, -0.09 | 0.67, 0.74 |
| T5 fifth | 1.95 | -0.70, -0.72 | -0.53, -0.53 | 0.74, 0.66 |
| T6 first (kp 12, cap 2) | 1.77 | +2.37, +1.76 | +1.41, +1.41 | 1.07, 1.04 |
| T6 second | 1.79 | +1.93, +1.57 | +1.41, +1.41 | 1.01, 1.05 |
| T6 third | 2.52 | -0.70, -0.79 | -0.88, -0.88 | 0.67, 0.64 |
| D7 (kd 0.5) | 1.26 | +1.32, +0.99 | +0.88, +0.88 | 1.11, 1.15 |
| D8 (kd 0.5) | 2.67 | -2.81, -2.90 | -2.55, -2.55 | 0.52, 0.56 |
| Elbow +10 (sitting 10) | 1.12 | +1.43, +1.34 | +1.41, +1.41 | 1.29, 1.40 |
| Elbow -10 (sitting 10) | 1.04 | -0.07, -0.17 | -0.62, -0.62 | 1.35, 1.53 |
| D5 (elbow +10, kd 0.3125) | 1.02 | +1.34, +1.24 | +0.97, +0.97 | 1.20, 1.39 |
| D6 (elbow -10, kd 0.3125) | 1.12 | -1.04, -1.12 | -1.67, -1.67 | 1.26, 1.45 |

(Positive: past the reference.) The model has the side right in twelve
of thirteen (T2g rests 0.26 degree on either side of its place), the
rest position within 0.6 degree in twelve, and T5's second lift 1.5
degree off. The elbow's holding figures are assumed (0.10 Nm + 0.45
load in both directions, in the range of sitting 8's detections).

**The taught motion on the same model** (`track_study.py`: the
reference and the gravity term from the joint's own track log, the
track's feedback and feedforward as in the program):

| Case | Largest error [deg] | RMS [deg] | At the end [deg] |
|---|---|---|---|
| Tilt on the arm (T4h: kp 8, cap 1, level 0.2 Nm) | 8.20 | 3.58 | +4.13 |
| The model, the same settings | 6.84 | 3.18 | +4.10 |
| kp 12, kd 0.5, cap 2, level 0.2 Nm | 4.19 | 1.81 | +1.28 |
| The same, the level following the load | 2.09 | 0.81 | -0.40 |
| The level at 0.75 and at 1.25 of the figures | 2.93, 1.85 | 1.08, 0.84 | +0.26, -1.32 |
| An arm with half, and with 1.3 times, the friction | 4.17, 3.51 | 1.42, 1.54 | +1.11, +0.03 |
| Elbow on the arm (sitting 12: candidate A, level 0.2 Nm) | 3.51 | 1.37 | +0.23 |
| The model, the same settings | 3.03 | 1.06 | +0.03 |
| The same, the level following the load | 2.19 | 0.67 | -2.14 |

- **The model stands where the arm stood** in T4h, and ends 4.1
  degrees off as the arm did.
- **A level that follows the load** (lifting and lowering each with its
  figure) takes the tilt's largest error from 4.2 to 2.1 degrees in the
  model; a quarter more or less changes little; on an arm with half the
  friction it does no worse than the flat level.
- **The elbow gains less** (3.0 to 2.2 degrees), and where it comes to
  rest at the end moves inside its friction band.
- **Not covered:** a step or a hold has no moving reference and gets no
  feedforward; where a joint rests after a step stays as coarse as D8
  showed. The floating joints, the gear's play and the model's own
  inertia error are not in this model.

**State:** an analysis and a model; no program change. A feedforward
level that follows the load is proposed to the owner and the reviewer
before anything is built.

### The reviewer's reading of the load analysis and of the proposal (2026-12-09)

The reviewer supports building the load-dependent friction term for
offline evaluation, and corrected the analysis and the validation. Each
of his figures was reproduced before it was taken over
(`~/rtctrl-dev-scratch/ffwd/`: `moves.py` and `fit.py` as corrected,
`matrix.py`, `matrix.txt`). The section above stays as written; what
was wrong or too strong in it is said here.

**What the fitted quantity is.** The commanded torque beyond the
modelled gravity, averaged over a swing. A swing from rest to rest
cancels the mean inertial torque of one joint with a constant inertia;
on this arm the floating joints can move, the inertia changes with the
posture, and the log holds the commanded torque. The figures therefore
contain more than friction.

**One swing was misread.** T3g's 13 degree swing crosses zero gravity
torque (-0.34 to +0.22 Nm) and was counted as lifting by its mean. It
has no single direction and is left out now, as are two such swings of
the elbow. In the track logs the gravity term is now taken row by row
(`tau_request - pd_tau_applied`, as the checker reconstructs it) in
place of a fitted sinusoid.

| Fit | As first recorded | Corrected |
|---|---|---|
| Tilt, lifting | 0.06 Nm + 0.40 load (11 swings) | -0.04 Nm + 0.45 load (10 swings, residual 0.09 Nm); through zero 0.43 load |
| Tilt, lowering | 0.05 Nm + 0.27 load | unchanged (5 swings) |
| Elbow, lifting | 0.31 load (15 swings) | -0.07 Nm + 0.39 load (14 swings); through zero 0.31 load |
| Elbow, lowering | 0.05 Nm + 0.35 load (12 swings) | 0.03 Nm + 0.37 load (11 swings) |

The load trend stays; the tilt's lifting slope moves by 0.05 with one
swing, which is how far these figures are identified.

**The thirteen steps are a reconstruction,** with each run's inertia
taken from its own swing. They show that the model is plausible; a
prediction at a new posture is untested.

**The comparison on a plant with half the friction was made wrongly.**
The section above says the load-following level "does no worse than the
flat level" there; it compared with the flat level on the nominal
plant. With the gains and bounds identical (kp 12, kd 0.5, cap 2 Nm,
feedforward bound 1.0 Nm, effort limit 2.5 Nm), each plant by itself:

| Plant | Level | Largest error [deg] | RMS [deg] | At the end [deg] | Stood while the reference moved [s] |
|---|---|---|---|---|---|
| Nominal | fixed 0.2 Nm | 4.19 | 1.81 | +1.28 | 4.3 |
| Nominal | 0.05 Nm + 0.33 load, both directions | 2.43 | 0.85 | -1.00 | 3.1 |
| Nominal | 0.05 Nm + 0.40 load lifting, 0.27 lowering | 2.06 | 0.80 | -0.44 | 3.2 |
| Half the friction | fixed 0.2 Nm | 1.88 | 0.76 | +0.23 | 2.8 |
| Half the friction | 0.33 both | 3.39 | 1.66 | +0.87 | 0.9 |
| Half the friction | 0.40 and 0.27 | 4.12 | 1.43 | +1.09 | 0.8 |
| 1.3 times the friction | fixed 0.2 Nm | 6.22 | 2.71 | +3.01 | 5.5 |
| 1.3 times the friction | 0.33 both | 4.42 | 1.33 | -0.54 | 3.9 |
| 1.3 times the friction | 0.40 and 0.27 | 3.57 | 1.55 | +0.02 | 3.9 |

- **On an arm with half the friction the load-following level is
  worse:** it stands less and errs twice as much. A check that only
  asks whether the joint follows would miss that.
- **The earlier sweep's rows** (a quarter more or less, the other
  inertias) ran with a 2.0 Nm feedforward bound and a 3.5 Nm effort
  limit, not with the proposed settings.
- **The validation, as the reviewer asks:** fixed and load-following
  level on each plant with identical gains and bounds, and tracking
  error, final error and time stood reported together.

**The reviewer's answers to the proposal's questions.**

- **Effort limit for the tilt's track:** 2.5 Nm; 3 Nm shows no gain on
  this reference.
- **Coefficients:** two fields in the law, zero by default, set equal
  for the tilt's first trial (0.33). The directional pair gains 0.05
  degree rms on the nominal plant, and three of the five lowering
  swings come from the run used to evaluate.
- **In the law:** the gravity term of the measured posture that
  `JointPd` already has; the clamp order kept (the 1 Nm bound applies
  to model, rotor and friction together, so a friction level of 1 Nm
  does not by itself mean a clamp); tests with opposite gravity signs,
  a reference at rest, and a reversal with an acceleration term.
- **Elbow:** stays at 0.2 Nm (the moving rms gains 0.4 degree, the end
  loses 2 degrees).
- **The eventual run:** T4h differs from the proposed run in kp, kd,
  cap and effort limit. A comparison that attributes a gain to the
  feedforward holds those four fixed and changes the friction law
  alone.

**State:** nothing built yet. The settings of a first tilt trial are
the reviewer's preference here and are fixed with the owner in that
sitting's sheet.

### The friction level that follows the load, as built, and the comparison in simulation (2026-12-09)

Built for offline evaluation as the reviewer supported; nothing ran on
the arm. Four commits (`54210b9`, `a858621`, `8ec741d`, `b40093a`).

**The law** (`JointPd::TrackFeedforward`). Two more figures, `load_lift`
and `load_lower`, both 0 by default:

    level = friction + (lift ? load_lift : load_lower) * |g|
    ff    = clamp(model + rotor * ddq_ref + level * tanh(dq_ref / blend), +-limit)

- **`g`** is the joint's gravity term at the measured posture of that
  update, taken before anything is added to the command.
- **`lift`** is `dq_ref * g > 0`: the reference moves the way the
  gravity term pushes.
- **The bound** acts on the three terms together, as before. A
  reference at rest gives no friction term.
- **With both figures 0** the old expression is used unchanged.
- **Unit tests:** zero figures against today's values; opposite gravity
  signs; a reference at rest; a reversal with an acceleration term; the
  bound on the sum (a level at the bound with an opposing term does not
  count as a clamp); refused values.

**The option.** `x7_pd --gains` takes `ff_lift` and `ff_lower` with
`--track` only, from 0 to 0.6 on the four large joints; on the three
small joints the keys are refused. Candidate A's table is unchanged,
and a run without the keys is the run it was. The log's `# track:` line
declares `ff_load_lift` and `ff_load_lower` (0 without the keys).

**The checker** recomputes the level per row from the gravity term
(`tau_request - pd_tau_applied`) and the reference's direction. Where
the printed values cannot decide the direction (a reference rate
printed as 0, a gravity term within its rounding of 0) it accepts
either figure. A log without the two keys is checked as before; the
track logs of sittings 12 and 14 still pass. The smoke test follows the
tilt's column on the emulator with the keys, and refuses six tampered
logs each for its own reason.

**The simulated arm** (`SimArm`). Its dry friction can follow the
joint's gravity holding torque: a share for the kinetic torque and one
for the static limit, each by direction, and a separate kinetic base
for lowering (added so that the test plant has the figures of the
analysis; it is test equipment, not part of the controller). Off by
default, and then the gravity term is never computed.

**The comparison** (`joint_track_sim_test.cpp`, `[tilt_load_ff]`, run
with the taught motion as `RTCTRL_TRACK_REFERENCE`). The tilt alone
follows the taught motion in the full arm simulation, the other joints
floating. Every cell has the same gains and bounds: kp 12, kd 0.5, cap
2 Nm, feedforward bound 1.0 Nm, effort limit 2.5 Nm.

| Plant | Level | Largest error [deg] | RMS [deg] | At the end [deg] | Stalled [s] | Updates with the feedforward at its bound |
|---|---|---|---|---|---|---|
| Nominal | fixed 0.2 Nm | 4.62 | 1.85 | +1.31 | 3.8 | 0 |
| Nominal | 0.05 Nm + 0.33 load, both ways | 2.15 | 0.84 | -1.48 | 2.8 | 0 |
| Nominal | 0.05 Nm + 0.40 load lifting, 0.27 lowering | 1.85 | 0.70 | -0.41 | 2.9 | 108 |
| Half the friction | fixed 0.2 Nm | 1.87 | 0.80 | +0.27 | 2.5 | 0 |
| Half the friction | 0.33 both ways | 3.49 | 1.65 | +0.88 | 0.8 | 4 |
| Half the friction | 0.40 and 0.27 | 4.19 | 1.44 | +1.13 | 0.7 | 74 |
| 1.3 times the friction | fixed 0.2 Nm | 5.91 | 2.69 | +2.97 | 4.6 | 0 |
| 1.3 times the friction | 0.33 both ways | 4.34 | 1.16 | +0.95 | 3.7 | 0 |
| 1.3 times the friction | 0.40 and 0.27 | 3.76 | 1.53 | +0.26 | 3.4 | 51 |

(The nominal plant: sliding 0.06 Nm + 0.40 load lifting and 0.05 Nm +
0.265 load lowering; holding 0.10 Nm + 0.61 load upward and 0.10 Nm +
0.45 load downward. "Stalled": the reference faster than 0.05 rad/s
while the reading stayed within one count over the 0.2 s before.)

- **The full simulation agrees with the one-joint model** within half a
  degree in the largest and the rms error of every cell; the error at
  the end differs by up to 1.5 degrees.
- **On the nominal and the stickier plant the load-following levels
  roughly halve the rms error.**
- **On the plant with half the friction the fixed level is better:**
  the load-following levels stall less and err about twice as much.
  The test asserts nothing across plants and prints the three figures
  together.
- **The feedforward's 1.0 Nm bound acts with the directional pair** (in
  108 of about 14,000 updates on the nominal plant) and not with 0.33.
  The one-joint model had no such update; the full simulation has the
  model's dynamic term in the sum.
- **The effort limit of 2.5 Nm never acted;** the largest torque beyond
  the gravity term was 1.72 Nm.
- **With the settings of the run in which the tilt stood** (kp 8, kd
  0.25, cap 1, fixed 0.2 Nm, effort limit 1.5 Nm) the nominal plant
  gives 6.1 degrees at the largest and 4.4 s stalled.
- **Asserted:** every cell finishes with finite figures, inside the
  feedforward's bound and the effort limit and under the motion stop's
  2 rad/s; on the nominal plant each load-following level has a smaller
  rms error than the fixed one.

**State.** The development build (`build-dev`) at these commits: no
warnings, full suite 889 of 889 in one run. An earlier run of the same
tree had two failures under the parallel load, each passing alone:
`gravity_demo_smoke` (the known silent failure) and `x7_pd_log_smoke`
(a wake 4.9 ms late in the wrist's hold). The operator's `build/` is
still the build of `26d7a95`. No sheet is cleared.

### The reviewer's reading of the implementation, and what the tilt sheet takes from it (2026-12-09)

The reviewer read `9b85972`, reproduced the nine rows of the comparison,
ran the controller's and the option's unit tests (99 passed) and the
checker on the track logs of sittings 12 and 14, and found no blocker
in the law. His review was offline. He supports preparing a sheet with
two runs of the tilt on the taught motion: the fixed 0.2 Nm level
first, then 0.05 Nm + 0.33 of the load in both directions, with
identical gains and the 2.5 Nm effort limit. Three findings, each
checked here:

- **One fixed-level run does not show "which plant the arm is".** The
  note to him said it would; that is withdrawn. A single run cannot
  tell friction from a different release posture, an error of the
  gravity model or a floating joint that moved. The first run is a
  measured baseline. How the runs are judged is fixed before the
  sitting, and less stalling alone does not count as better tracking:
  on the plant with half the friction the load-following level cuts
  the stall from 2.47 s to 0.81 s and raises the rms error from 0.80
  to 1.65 degrees.
- **The two models were compared over different windows.** The full
  simulation scores the rows of the motion whose reference moves; the
  one-joint study also counted the home move. On `t4h-track.csv` that
  is 2070 more rows, and the rms error is 3.74 degrees over the motion
  against 3.58 with the home move (reproduced). Scored over the
  motion alone (`~/rtctrl-dev-scratch/ffwd/matrix_window.py`), the
  one-joint model's nine cells are within 0.43 degree of the full
  simulation's in the largest error and within 0.25 degree in the rms
  error, so the earlier sentence holds over one window as well; its
  figures above are the study's own window.
- **The speed stop of a tracking run is 4 rad/s by default;** the
  simulation checks every joint against 2 rad/s. The sheet's commands
  carry `--speed-stop 2`, as the earlier tracking runs did.
- **The feedforward's 1.0 Nm bound and the shared level:** no update at
  the bound on the nominal plant and four on the one with half the
  friction, as the table says. "Not with 0.33" above was too short.

**For the sheet** (sitting 18, `RUNSHEET-TILT-FF.md` in the review
notes):

- **The scoring** (`~/rtctrl-dev-scratch/s18/track_assess.py`) takes
  its windows from the log's own track state: the motion's rows with a
  moving reference for the largest and the rms error and the time
  stalled (the simulation's definitions), and the 0.2 s from 1.8 s to
  2.0 s after the motion's end for the final error. It prints the
  release posture and the tilt's gravity term of each run. Tested in
  32 cases on `t4h-track.csv` and rewritten copies of it.
- **The verdict's rule,** fixed beforehand: better when the rms error
  is at most three quarters of the fixed run's and the largest error
  no larger; worse from one and a quarter times; otherwise no clear
  difference. The final error and the time stalled are printed beside
  it and decide nothing. No verdict when a run did not complete, when
  two runs differ in a setting other than the friction level, or when
  their gravity terms on the first posture are more than 0.3 Nm apart.
- **A third run** repeats the fixed level after the load-following one
  (an addition to the reviewer's two, offered to him and to the owner):
  it shows how far two runs with the same setting differ.
- **The posture** is set by plumb and level (the upper arm upright,
  the forearm level), not from memory. The elbow's bend sets the
  tilt's load on the motion; by one fit of the gravity terms of nine
  tilt logs (0.02 Nm rms) the load on the first posture stays between
  1.66 and 1.91 Nm for a bend of 60 to 110 degrees.
- **Less friction than the logs suggest** (printed rows of the
  comparison, `RTCTRL_TILT_LOAD_SCALES`): with a tenth of the plant's
  friction the load-following level errs by up to 5.6 degrees and
  reaches 0.96 rad/s (the fixed level: 1.4 degrees, 0.27 rad/s); with
  a quarter, 5.1 degrees and 0.84 rad/s. Under the motion stop in
  every case.
- **From the upright release** (the sheet's; the table above is
  released on the first posture) the largest error, the rms error and
  the time stalled are: on the nominal plant 4.20 degrees, 1.85, 3.9 s
  with the fixed level and 2.41, 0.87, 2.9 s with the shared one; with
  half the friction 1.89, 0.81, 2.6 s and 3.51, 1.67, 0.8 s; with 1.3
  times 6.26, 2.79, 5.1 s and 4.14, 1.15, 3.8 s. The rule would say
  better, worse, better. The error at the end of the shared level on
  the nominal plant is -0.89 degrees here and -1.48 released on the
  first posture.
- **Both commands** were started on the operator's build against a
  port that does not exist and run on the emulator, from the upright
  release (the emulated arm stands, so the run ends as not arrived)
  and from the motion's first posture (followed to its end); the logs
  pass the checker and the scoring.

**State.** The operator's `build/` is rebuilt at `9b85972`: no
warnings, full suite 889 of 889. The commit after it adds the printed
rows to a hidden simulation case and changes no program. No sheet is
cleared.

### The reviewer's reading of the tilt sheet: two things closed before clearance (2026-12-09)

The reviewer supports the three runs (the fixed level, the
load-following level, the fixed level again), found the three commands
as designed, and reran the checker on the four saved emulator logs
(all passed). He held clearance until the between-run decision and the
comparison enforce what the sheet says. Both were closed on saved
logs; nothing ran on the arm.

- **The between-run report could end in "next run allowed: yes" while a
  flag asked for a pause** (reproduced: the emulator's log of the
  load-following run raised three flags and ended so). The check now
  ends in one line, `DECISION: NEXT RUN ALLOWED` or `DECISION: PAUSE
  FOR REVIEW` (`~/rtctrl-dev-scratch/s18/between.py`). Allowed needs
  all of:
    - **the log's checker passing;**
    - **no flag, or exactly one,** the tilt's offset at rest after the
      motion (`off-reference: after`);
    - **the track completed** and none of the scores' vetoes;
    - **an ordinary end on the bus:** no failed read or write, no stop;
    - **the shutdown confirmed** by the operator's console text (its
      `RUN OVER` line, no `SHUTDOWN FAULT`, and the log's own engage
      time in it). The log does not record the shutdown, so without
      the text the decision is a pause.

  Tested on the rule in 38 cases and on seven saved logs: that emulator
  log now pauses, an emulator run carried along the motion that ends
  2.8 degrees off is allowed, and `t4h-track.csv` pauses (it also had
  the feedback at its cap).
- **The comparison trusted the order of its arguments** (reproduced:
  the two emulator logs the wrong way round got a verdict). It now
  checks the roles: the first and third log must declare the fixed
  level (0.2 Nm, both shares 0), the second 0.05 Nm with 0.33 and
  0.33, and the three must be different files of different runs (their
  first feedback stamps differ). Swapped logs, one log given twice or
  three fixed runs give no verdict. 45 cases.
- **Three runs, decided before the first.** If the third is not made or
  is vetoed, the first two are reported as figures and the planned
  comparison has no verdict.
- **"Better" is better tracking during the taught motion** and is
  labelled so: the rule allows a larger offset at rest. The limits
  (0.75 and 1.25 of the rms error, with the largest error no larger)
  stand as prespecified engineering thresholds.
- **A figure corrected:** on `t4h-track.csv` the script's diagnostic
  for the home move and the motion together printed 3.55 degrees,
  because it counted the home move's resting rows; over the
  moving-reference rows of both it is 3.58 (the figure quoted to the
  reviewer, which came from a separate computation). The script now
  prints 3.58. The score itself, 3.74 degrees over the motion, and the
  +4.13 degrees at the end were right.

**State.** The sheet's second version and its cover note are with the
owner for confirmation. No sheet is cleared.

### The reviewer's reading of the sheet's second version: cleared for the owner's go, one rule added (2026-12-09)

The reviewer supports proceeding with sitting 18 on the owner's go: the
between-run decision and the role checks hold on the saved logs, and
the three commands are unchanged. One gap remained, in the final
report only:

- **The comparison read the logs but not the between-run decisions**
  (reproduced: with the two fixed emulator runs that the between-run
  check pauses, and the load-following run it allows, the comparison
  printed "better"). During the sitting the first two decisions hold
  back the next run; the third run has no next run, so its pause is the
  one easiest to overlook.
- **The rule, his:** a verdict is accepted only when all three
  log-and-console checks ended in `DECISION: NEXT RUN ALLOWED`. If any
  is missing or says `PAUSE FOR REVIEW`, the measurements are reported
  with no verdict.
- **Enforced** by `~/rtctrl-dev-scratch/s18/final.py`: the between-run
  check on each log with its console, then the comparison, then one
  line, `FINAL: ...`. Seven cases on emulator logs: three allowed runs
  give the comparison's verdict; his case, the third run alone paused,
  a console not kept, two consoles exchanged and logs in the wrong
  roles each give no verdict.

**State.** The sheet's third version (this one rule added) is with the
owner. A powered run needs his go.

### Sitting 18: the tilt on the taught motion with both friction levels, no verdict by the sheet's rule (2026-12-09)

Four powered runs and two clean torque-off probes on the operator's
build of `9b85972`, by the third version of the sitting's sheet for the
first two runs and outside it for the last two. The tilt under the PD
(`kp=12,kd=0.5,cap=2`, effort limit 2.5 Nm, velocity hysteresis, speed
stop 2 rad/s), six joints floating; every run completed its track and
was ended by the operator with the verified shutdown; no cap, bound or
limit acted in any run; the operator heard no knock. Each log passes
`check_float_log.py --pd`. Raw logs are in the private archive
(`near1k-s18-20261209/`).

**What happened, in order.**

1. **F1** (fixed 0.2 Nm): clean, `DECISION: NEXT RUN ALLOWED`.
2. **F2** (0.05 Nm + 0.33 of the gravity term): `DECISION: PAUSE FOR
   REVIEW`, for two reasons. One read failed (one timeout, one feedback
   interval of 5.84 ms, 13.7 s into the motion with the tilt almost at
   rest; the loop recovered at the next read). And the floating forearm
   twist (servo ID 6) crept 46.8 degrees, past the 30 degrees of the
   log's `passive-travel` flag and under the sheet's quarter turn at
   the arm.
3. **By the sheet the sitting ends there:** the third run needs an
   allowed decision after the second, no run is repeated, and the
   comparison has no verdict.
4. **The owner chose to see whether F2 reproduces.** Asked whether to
   repeat it now outside the verdict, to ask the reviewer first, or to
   end the sitting, he chose the repeat; after a clean probe under a
   new name (`probe2.csv`) he ran F2's command once more
   (`f2-tilt-load-2.csv`): clean, no flag.
5. **He then ran the fixed level again** (`f3-tilt-fixed.csv`, the
   sheet's third command), as a second run outside the sheet: clean,
   its one flag the allowed `off-reference: after`.

**The planned comparison: `FINAL: NO VERDICT`.**
`~/rtctrl-dev-scratch/s18/final.py` on `f1-tilt-fixed.csv`,
`f2-tilt-load.csv`, `f3-tilt-fixed.csv` with their consoles: F2's
decision is not `NEXT RUN ALLOWED`. The rule was fixed before the
sitting and is not reread afterwards; the figures below are
measurements.

| Figure | F1, fixed | F3, fixed | F2, load | F2 again, load |
|---|---|---|---|---|
| Largest error in the motion [deg] | 6.12 | 4.27 | 3.78 | 3.54 |
| Rms error in the motion [deg] | 2.16 | 2.00 | 1.10 | 1.15 |
| Mean error in the motion [deg] | +1.11 | +1.06 | -0.62 | -0.65 |
| Stalled [s] | 3.87 | 3.67 | 2.71 | 2.85 |
| Fastest, tilt [rad/s] | 0.39 | 0.34 | 0.55 | 0.55 |
| At the end, 1.8 to 2 s after the motion [deg] | +1.49 | +2.63 | -0.94 | -1.15 |
| Feedback and feedforward there [Nm] | -0.31 | -0.55 | +0.20 | +0.24 |
| On the first posture, from the reference [deg] | +1.93 | +1.76 | +0.35 | +0.44 |
| Gravity term on the first posture [Nm] | 1.82 | 1.77 | 1.86 | 1.79 |
| Released at: tilt, elbow [deg] | +3.1, -89.1 | +6.5, -97.0 | +3.7, -90.1 | +6.2, -97.1 |
| Feedforward, largest [Nm] | 0.41 | 0.39 | 0.92 | 0.88 |
| Feedback and feedforward, largest [Nm] | 1.47 | 1.27 | 1.52 | 1.47 |
| Failed reads | 0 | 0 | 1 | 0 |
| Upper-arm twist (ID 4), travel [deg] | 12.1 | 6.8 | 14.9 | 14.2 |
| Forearm twist (ID 6), travel [deg] | 0.1 | 0.1 | 46.8 | 0.1 |

- **Each level's two runs agree.** Rms error 2.16 and 2.00 degrees
  with the fixed level, 1.10 and 1.15 with the load-following one; the
  four gravity terms on the first posture lie within 0.09 Nm.
- **The load-following runs have about half the rms error:** 0.51 to
  0.58 of a fixed run's in the four pairings, and the largest error is
  smaller in each. The sheet's rule, applied for description with the
  repeat in F2's place, reads "better" against both fixed runs
  (`runs/descriptive-with-the-repeat-NOT-A-VERDICT.txt`). That is not
  the sitting's verdict: the repeat was not in the plan, and it was
  made after F2's figures were known.
- **The offset changes side along the motion and at the end.** With
  the fixed level the tilt rests above its reference at the end (+1.5
  and +2.6 degrees, the PD pulling down with 0.3 and 0.6 Nm); with the
  load-following level below it (-0.9 and -1.2 degrees, 0.2 Nm). The
  mean error along the motion has the same two sides. **The arrival on
  the first posture does not:** all four runs arrive above the
  reference, the load-following ones closer (+0.35 and +0.44 degree
  against +1.93 and +1.76). (An earlier wording here extended the
  change of side to the arrival; the reviewer corrected it.)
- **The tilt moves in quicker jumps with the new level:** 0.55 rad/s
  at its fastest in both runs against 0.34 and 0.39, with the reference
  at 0.23 at most. Far under the 1.6 rad/s of the scores' veto.
- **Against the full-arm simulation from the upright release** (the
  nominal friction scale): fixed 4.20 degrees largest, 1.85 rms, +1.30
  at the end, 3.94 s stalled, 0.36 rad/s; load-following 2.41, 0.87,
  -0.89, 2.94 s, 0.40 rad/s; rms ratio 0.47. Measured: ratio 0.51 to
  0.58, the same sides at the end, both levels with a larger error than
  simulated, and faster jumps with the new level than simulated.

**Open, each seen once in four runs and not explained.**

- **The failed read.** One timeout of the bounded read in 116,434
  cycles of the four runs, none in the 120,003 cycles of the two
  probes; the loop tolerates up to three in a row and the servos held
  their last command over the gap (the tilt's torque changed by 0.03 Nm
  across it). The second probe and both later runs were clean.
- **The forearm twist's creep.** Released at +4.7 degrees (wrist flex
  +0.3 degree), it stood until 9.1 s into the motion, then rolled at
  5.0 degrees per second, slowing to 4.2, and was still rolling when
  the operator ended the run 4.6 s after the motion. The float asked
  3 to 7 mNm of it throughout (its gravity term), as in the three runs
  in which it stood (1 to 2 mNm). It began while the tilt went forward
  from 16 towards 27 degrees. Sitting 14's U4h showed a creep at the
  same 5 degrees per second before its fast roll; here it stayed slow.
  It is a joint that only floats in these single-joint runs.
- **The upper-arm twist (servo ID 4) turned 7 to 15 degrees by itself
  in every run,** with either level: 11 s into the motion in F1 and F3
  (+12 and -7.5 degrees); in the two load-following runs from the rest
  before the motion into its first 0.6 s (+12 degrees in each) and 2
  degrees more at 1.3 to 2.0 s; then standing. The operator
  saw it as the hand rolling a little and stopping.

**Departures from the sheet,** both on the owner's decision at the arm
and named to the reviewer: a completed run was repeated, and a run was
made after a `PAUSE FOR REVIEW`. The sheet's stop rule for a failed
read (a clean probe under new names first) was kept. The scan of the
sheet's section 0 was not pasted and was not seen here; both probes
list all eight servos with torque off and no hardware error.

### The reviewer's reading of sitting 18: the fixed level stays, and a floating forearm that follows its own goal current (2026-12-09)

The reviewer replayed the decision tools on the three planned logs with
their consoles and compared the nine files with the manifest: the
planned result is `FINAL: NO VERDICT`, the repeat is descriptive. He
corrected one sentence (the arrival on the first posture, above).

- **The tilt's level: the fixed 0.2 Nm stays.** The note that reported
  the sitting proposed to carry the load-following level into the
  all-joint design as a candidate. That proposal went against the
  sheet's own sentence, written before the sitting: with no verdict
  the fixed 0.2 Nm stays. The reviewer holds to it: the four ratios
  reuse the same four runs, the repeat was chosen after F2's figures
  were known, and active control of the other joints changes the
  experiment again. He supports a new prespecified single-joint
  comparison before the load-following level is promoted, and the
  fixed level for the all-joint design until then.
- **The failed read:** the loop, its limits and the clean-probe rule
  stay; the cause is unknown; no further look at the log is asked
  before another sheet. Across the 5.84 ms interval the tilt's reading
  was the same and its request went from 2.830 to 2.799 Nm.
- **The forearm twist's creep began with its own goal current** (his
  finding, checked here). In F2 the logged goal current of servo ID 6
  went from 0 to 1 count 9.019 s into the motion, with the joint still
  on its release reading; 0.1 s later it had moved 0.35 degree. In the
  other three runs the goal stayed at 0 and the joint stood: the
  float's request for it stayed under 2.4 mNm there and reached 3.0 mNm
  in F2, which is where the command becomes one count.
- **Sitting 14's `u4h-track.csv` shows the same steps** (checked here
  after his reading): the forearm twist stood with a goal of 0 counts,
  crept at 5 degrees per second from the row its goal became 1 count
  (request 3.0 mNm), and rolled at 40 to 55 degrees per second from the
  row it became 2 counts (9 mNm). In both logs the request grows as the
  joint turns, in the direction it turns.
- **This was already in the record, and sitting 18's report missed
  it.** Sitting 13's section ("Why the floating forearm twist rolls")
  found the same on `w1-hold.csv` and counted it over the logs up to
  then: 30 of 58 seconds at one count rolling, at a median of 4.75
  degrees per second, against 5 of 900 seconds at zero counts; this
  servo's friction is of the order of one count of current (about
  5 mNm). So the creep in F2 is the known one-count roll, not a new
  open item: the report and the section above call it "not explained",
  which was wrong. What inside the servo sets the steady speed is still
  not known.
- **The live rule for a floating forearm, tightened for any further
  single-joint track** (his): a sustained roll that nothing commanded
  ends the run with the hands-off ENTER when it is seen, also in the
  window after the motion; an early end gives an incomplete score; the
  power cutoff stays for a roll that speeds up or a loss of clearance.

**State.** No sheet is cleared. The owner then chose the all-joint run
with the fixed level on the tilt (next section).

### The all-joint run with the fixed level: the design and its simulation (2026-12-09)

**The owner's decision after sitting 18.** The next sitting is the
all-joint run, with the tilt's friction level fixed at 0.2 Nm as the
sheet's rule left it. The level that follows the load is not promoted;
a fresh single-joint comparison, planned in advance, stays the only
route to it.

**What existed.** `JointPd` already ran several joints: gains, cap,
feedforward and effort limit are per joint, one track is shared, the
home move lasts what the farthest joint needs, and an arrival failure
or a loss on any joint makes every enabled joint hold its own reading.
The app ran one joint only (`--joint NAME`), with one group of PD
columns in the log, and the checker and the three tools read that one
joint.

**The design sent to the reviewer** (`MESSAGE-52.md`):

- **Mode:** `x7_pd --joint all --level A`, on the reply-paced loop
  only, as a hold or with `--track`. No step, lift-only, grid or probe
  there. `--gains NAME:KEY=VALUE,...` once per joint; candidate A's
  table is not changed.
- **Figures for the run** (Kp, Kd, cap, friction level, effort limit):
  pan 8, 0.375, 1.0, 0.1, 1.5; tilt 12, 0.5, 2.0, 0.2 fixed, 2.5;
  upper-arm twist 8, 0.3125, 1.0, 0.1, 1.5; elbow 8, 0.25, 1.0, 0.2,
  1.5; forearm twist 5, 0.25, 0.5, 0.02, 1.0; wrist flex 5, 0.25, 0.5,
  0.08, 1.0; wrist rotation 5, 0.25, 0.5, 0.05, 1.0. The tilt's gains
  are sitting 18's, not an established step candidate; the forearm
  twist's 0.02 Nm and the wrist flex's 0.08 Nm would run on the arm
  for the first time.
- **Log:** the PD columns once per joint; a track row goes from 98 to
  148 fields.

**The two small joints' levels, screened one joint at a time** (the
reviewer's request of 2026-12-07; 72 runs each, 54 of them with a
breakaway up to 0.5 Nm; velocity hysteresis on):

| Joint, level | Completed of 54 | Largest error [deg] | Fastest [rad/s] | Runs at the cap: completed, all 54 |
|---|---|---|---|---|
| forearm twist, 0.05 Nm | 42 | 5.08 | 0.81 | 1, 5 |
| forearm twist, 0.02 Nm | 42 | 5.43 | 0.81 | 2, 8 |
| wrist flex, 0.05 Nm | 42 | 5.64 | 1.35 | 4, 8 |
| wrist flex, 0.08 Nm | 52 | 6.47 | 1.41 | 16, 16 |

No run completes at a breakaway of 1.0 Nm. (The design note gave the
cap counts of the completed runs only; the reviewer supplied the
counts over all 54.) In no completed run does the cap act in 1000
updates or more in total (at most 923).

**The simulation** (`tests/integration/arm_track_sim_test.cpp`: the
real `JointPd` on seven joints, configured as the app configures it,
on the taught motion; released upright unless said, home move
12.57 s for the pan's 96 degrees). Largest error in the motion per
joint [deg], pan to wrist rotation, and the hand's largest and rms
error:

| Run | Pan | Tilt | Twist | Elbow | Forearm | Flex | Wrist | Hand [mm] |
|---|---|---|---|---|---|---|---|---|
| nominal | 0.41 | 4.75 | 0.73 | 2.51 | 0.51 | 1.04 | 0.65 | 30.2, 12.6 |
| friction x 0.5 | 0.94 | 1.96 | 0.80 | 1.35 | 0.59 | 1.29 | 0.37 | 17.7, 5.9 |
| friction x 1.5 | 0.64 | 5.31 | 1.10 | 4.01 | 0.48 | 1.29 | 0.92 | 42.5, 21.9 |
| nearly free | 1.25 | 1.30 | 1.12 | 2.50 | 0.52 | 1.48 | 0.42 | 16.7, 7.1 |
| rotor 0.005 | 0.41 | 4.19 | 0.57 | 2.18 | 0.31 | 1.00 | 0.57 | 28.4, 12.4 |
| rotor 0.05 | 0.77 | 4.42 | 0.65 | 2.27 | 2.01 | 4.16 | 0.56 | 32.2, 12.4 |
| released on the first frame | 0.41 | 4.93 | 0.73 | 2.51 | 0.51 | 1.04 | 0.65 | 34.2, 12.6 |
| the table as it is | 0.41 | 5.56 | 0.73 | 2.51 | 0.51 | 1.04 | 0.65 | 38.9, 16.8 |

- **Every healthy run completes,** and no cap, feedforward bound or
  effort limit acts in any of them.
- **The tilt sets the hand's error.** Its nominal figures (rms 1.90
  degrees, 3.97 s stalled, +1.20 degrees at the end) are close to
  sitting 18's two fixed runs.
- **The tilt arrives near the tolerance** after the slow home move:
  +3.46 degrees nominal, +4.82 degrees with 1.5 times the friction,
  against 5 degrees.
- **A pan held by 5 Nm** ends the track in a hold, in the home move or
  in the motion, and every joint stops within 0.03 degree of its
  reading; on a made motion the arm travels up to 0.57 degree after
  the hold begins.
- **A tilt held by 5 Nm completed the motion standing:** its column
  spans 19 degrees, so the loss watch's 20 degrees are never reached;
  the feedback sat at its 2 Nm cap for 4352 updates and the hand was
  60 mm off. This is the case the reviewer's reading turns on.

### The reviewer's reading of the all-joint design: a stall watch and one more run before the full track (2026-12-09)

He replayed the blocked tilt and reproduced it, and ran the two
ordinary simulation tests. He supports the mode, the shared home move,
the fixed 0.2 Nm on the tilt, the tilt's figures with the 2.5 Nm
effort limit, and carrying the two new small-joint levels into the
staged sitting without single-joint sittings of their own. Before the
first full taught track he asks for two things:

- **A response in the program to a joint that pushes at its limit
  without moving:** a moving reference, feedback that stays saturated,
  and no real encoder progress end the motion for all seven joints,
  with the joint and the reason named. The 20 degree loss watch stays.
  A standing joint alone is a poor trigger: the tilt accumulated 3.67
  to 3.87 s of stall in sitting 18's fixed runs without reaching its
  cap. A regression test must make the blocked case leave tracking
  and the healthy cases finish (the hidden taught test only checked
  bounds).
- **One run between the hold and the track:** the shared home move and
  a dwell on the first posture, with the track's gains and bounds and
  a constant trajectory. The full track's repeat is conditional on the
  first track's checks.

And, accepted as he wrote them:

- **Window:** given explicitly; from the upright release it needs
  about 32 s before any time for scoring after the motion, and the
  30 s default is too short. The hold keeps its displacement stop.
- **Arrival:** 5 degrees and 0.5 rad/s stay. `NOT ARRIVED` is an
  expected powered hold that needs a hands-off end and a review
  before another run; the note's "harmless" overstated what the
  simulation shows.
- **Checker:** replay the recorded motion, identified by its
  checksum, against each joint's logged reference at the shared
  motion time, and test it with two columns deliberately exchanged: a
  log can be consistent in itself and still send a reference to the
  wrong servo. Report the rms over the whole motion and over the rows
  whose reference moves.
- **Clearance along the pan's sweep:** he asks to check it. The owner
  has checked it and holds that responsibility; the sheet describes
  the sweep and sets no check.

### The all-joint mode as built: the stall watch, and a checker that replays the motion (2026-12-09)

**The mode** (`x7_pd --joint all --level A`, reply-paced loop only):

- **A hold or a track of all seven arm joints,** the gripper floating.
  Every other motion option is refused by name before any bus contact.
- **`--gains NAME:KEY=VALUE,...`** once per joint, each list checked as
  one joint's is; the load shares (`ff_lift`, `ff_lower`) are not
  offered there.
- **One home move for all joints,** decided at the release marker: the
  farthest joint sets its length, and the console names that joint.
  From the upright release it is 12.57 s (the pan's 96 degrees).
- **The log** has `run_mode: arm-pd`, one `# pd_joint:` line and one
  group of PD columns per joint (reference, its rate and acceleration,
  velocity estimate, feedback, model term, bounded feedforward,
  applied torque, and one flags column for the cap, the feedforward
  bound and the effort limit), and one `# pd_joint_summary:` line per
  joint. A track row has 148 fields (98 before), about 1.13 kB.
- **A single joint's run is unchanged:** the same texts, the same log.
- **Loop timing on the emulator with the wide row:** about 948 Hz,
  with a largest feedback interval of 1.2 to 1.8 ms in the track runs.
  Two of the emulator's hold runs had one read timeout each (an
  interval of 5.2 ms, recovered and accounted for by the checker).
  The log writer's queue bound (48 MiB) was not changed.

**The stall watch** (`JointPd`, off unless set; the all-joint track
sets it, a single joint's track does not):

- **Rule:** while the reference moves (the home move and the motion),
  a joint whose feedback cap acted in every update for 1.0 s, on one
  side, without its reading coming 0.5 degree closer to the reference
  since the watch began, ends the track for every joint in the powered
  hold a loss ends it in. The watch starts again whenever the joint
  has come 0.5 degree closer, stops when the cap does not act, and is
  not kept over the rest before the motion. The loss watch is decided
  first.
- **Why these figures:** the cap never acts in the eight healthy
  all-joint simulations; in the twelve track logs of sittings 11 to 18
  it acted in one run only, for 0.64 s (the tilt at the table's gains,
  sitting 14), and never with sitting 18's gains; in the small joints'
  screens no completed run has the cap acting in 1000 updates in
  total. The blocked tilt sat at its cap for 4.4 s. 0.5 degree is
  about six encoder counts: one or two counts of flicker cannot keep
  restarting the watch on a joint that stands.
- **In simulation:** the eight healthy taught runs end `DONE` with no
  watch broken. The blocked tilt ends in a hold 13.5 s into the
  motion (its feedback reaches the cap at 12.5 s: until then the tilt
  stands inside the cap, up to 9.5 degrees off, and nothing in the
  program ends that). The blocked pan and the blocked elbow end in a
  hold during the home move, one second after their feedback caps.
- **Two defects found by its tests and fixed before the commit:** a
  watch begun at the end of the home move went on counting through
  the rest and could fire as the motion started; and the feedback of
  an update with a reading that is not a number was taken for a push.
- **An older weakness seen on the way, not changed:** an infinite
  reading leaves `JointPd`'s velocity estimate, and so its feedback,
  not a number for the rest of the run. Readings are integer encoder
  counts, so the bus cannot give one.
- **Console and log:** `arm TRACK STALLED at ...` names the joint;
  the `# track:` line carries `stall_time_s` and `stall_progress_rad`,
  the `# track_summary:` line the watch's record.

**The checker** (`check_float_log.py --pd` on an arm-pd log):

- **Every joint gets what one joint got:** the figures against the
  table and the `--gains` bounds, the law and its three bounds on
  every row, the request against gravity plus the applied torque, the
  shared state machine, and the arrival, loss and stall watches
  replayed from the rows (a watch that should have fired and did not
  is a failure, as is one recorded on the wrong joint).
- **The recorded motion is replayed.** A track log is accepted only
  with `--track-motion FILE.zvs`: the file's SHA-256 must be the
  log's, and every joint's reference, rate and acceleration on every
  row of the motion is compared with the motion's own value for that
  joint at the shared motion time. The replay is a Python port of the
  app's reader and spline (`tests/integration/track_motion.py`),
  compared with the C++ double for double by a test of its own; on
  the taught motion 404 samples differ by exactly 0.
- **The exchanged pair:** a run made from a motion with two columns
  exchanged, relabelled as the original motion, passes every other
  check and fails the replay, which names both joints. Thirteen more
  tampered copies fail with the joint or the key at fault named, as
  do a wrong motion file and a track log given without its motion;
  eight further tamperings made by hand afterwards all failed.
- **The tools** (`pd_osc.py`, `pd_phases.py`, `pd_track.py`) report
  every joint of such a log; `pd_track.py` gives the rms over all
  rows of the motion and over the rows whose reference moves.
- **A limit:** in the emulator the servos stand still under current,
  so the test suite's all-joint logs have one posture each. One log
  with all seven joints carried along the home move by the emulator
  (14 to 97 degrees each) was made by hand and passes; the first logs
  of a free arm will come from the sitting's hold and its dwell run.

**The dwell run** (the reviewer's intermediate run) needs no new code:
its motion is the taught motion's first frame repeated 500 times
(5.4 s with the spline's rests). On the emulator the command runs:
with standing servos the pan's feedback caps as the home move leaves
it and the track ends `TRACK STALLED` after one second; with the
joints carried along the home move the run arrives, dwells and ends
`DONE`, the pan at its cap for 4852 rows on the way without a stall,
because it kept coming closer.

**Tests at `87d86a4`.** The full suite on the development build:
920 of 921 pass. The one failure is `x7_float_log_smoke`, which ended
without a message 24 s into the parallel run (twelve jobs) and passes
when run alone, three times of three afterwards. That smoke has
failed under a loaded host before (a long feedback interval, an open
item); whether this failure is the same was not established. The
operator's `build/` is not rebuilt yet.

**State.** No sheet is cleared. The implementation goes to the
reviewer next (`MESSAGE-53.md`); the sheet follows his reading.

### The reviewer's reading of the implementation: a false report the checker passed, and two figures for a stall (2026-12-10)

He read the four commits offline on the development build (the checker
on the relabelled pair, the port's comparison on all six generated
motions, 17 unit cases and the three `[arm_track]` cases; not the full
suite, not the arm). **The controller is ready for the sheet's
drafting.** He keeps 1.0 s, 0.5 degree and the powered hold, and
agrees to leave a joint that sticks below its cap to observation and to
the reading after the run. Two findings, both reproduced here and
closed, and corrections of wording:

- **The checker accepted a false `bad_sample` report.** With
  `bad_sample=0` changed to `bad_sample=1` in a copy of a completed
  all-joint log, the checker exited 0: that key relaxes the check of
  the motion's length, and the last check asked for the state `DONE`
  alone. The replay now samples the recorded motion where the track
  ended and at its end, and refuses the report when every arm joint's
  value there is finite (`JointPd` ends a track on a bad sample only on
  a value that is not finite). His one-field change is a seventeenth
  tampered copy in the smoke (`f9f0723`). For the sheet a completed
  track is `DONE` and `bad_sample=0`, both.
- **The tool's "stalled" was not sitting 18's.** The all-joint
  `pd_track.py` reported under that word the longest time on the stall
  watch (at the cap without progress). Sitting 18's figure and the
  simulation's is the encoder's: the time in which the reference moves
  faster than 0.05 rad/s while the readings of the 0.2 s before stay
  within one count. A tilt held by its friction below its cap has
  seconds of the second and none of the first. The tool now reports
  both, as the time standing and the time on the stall watch, for the
  home move and the motion (`a7d6175`). On sitting 18's four logs the
  time standing is 3.87, 2.71, 2.85 and 3.67 s, what that sitting's
  scoring script gave.
- **What the 0.5 degree measures:** the reading's travel in the
  direction the capped feedback pushes, since the watch began. It is
  not the error shrinking: a reference that moves faster can leave the
  joint farther off while it travels. The section above and the
  console said "closer to the reference"; the console, the
  instructions, the checker's and the tool's texts and the comments
  now say "the way it is pushed" (`96b3f96`, no behaviour changed).
- **Where the watch runs:** in the home move and through the whole
  motion, a dwell on one frame included (the two states, not only the
  updates in which the reference moves, as the section above put it).
- **1.0 s is an initial setting** supported by the recorded runs, no
  more. The screens' "at most 923 capped updates in one run" is a count
  of updates and bounds no elapsed time on a reply-paced loop.

**The operator's build and the sheet's commands** (2026-12-10):

- **`build/` rebuilt at `96b3f96`.** Its full suite in the parallel
  run (twelve jobs): 919 of 921. The two failures are timing smokes
  outside the all-joint mode: `x7_pd_log_smoke` (a single joint's run
  on the timer, aborted without a release marker 12 s into the suite)
  and `x7_float_reply_smoke` (one read timeout of the emulator where
  the phase asks for none). Both passed alone three times of three
  afterwards; their cause under load was not established.
- **The three commands** (hold, dwell, taught motion) parse and reach
  the port on that build. The track's 40 s window needs the outer
  deadline given as 50 s.
- **On the emulator with standing servos** every track ends `TRACK
  STALLED` on the pan a second after the home move leaves it, 15
  degrees off.
- **On the emulator with all seven joints carried** along the home
  move and the motion (`dxl_emu --ramp`, 624 ramps), the taught motion
  is followed to its end with no bound acting, and the checker
  replays all seven joints' references on its rows: the first log of
  a moving all-joint track through the checker and the tools. Two
  facts of the emulator had to be found for it: its ramp clock counts
  1 ms per pass of its loop, which on a reply-paced run is 0.949 of
  the run's time; and a ramp of less than half a count moves nothing,
  so the ramps go between whole counts.
- **Read timeouts on the emulator in the long runs:** four of the six
  40 s track runs had one or two (of 37 000 reads each), the dwell
  and hold runs none. The emulator under ordinary scheduling; the arm
  has shown none in its tracking runs so far. A run with a failed
  read pauses the sitting by the sheet's rule.
- **The check between two runs of the sitting**
  (`~/rtctrl-dev-scratch/s19/between.py`, outside the repository as in
  sitting 18): the checker with the motion's replay, the three tools,
  and one decision line. A completed track is `DONE` and
  `bad_sample=0`, both read from the log. Its rule passes 44 cases,
  and the script gives the expected decision on the emulator's logs.

### The reviewer's reading of the sheet: the decision between two runs (2026-12-10)

He closed both findings of the implementation (the checker refused his
one-field change; the time standing gave sitting 18's 3.87, 2.71, 2.85
and 3.67 s) and found the sequence of runs appropriate: no further
powered stage, no change to the controller. Three points on how the
sheet reads its logs, each as he read the code, and two edits:

- **The dwell was judged as motion.** `pd_osc.py` put the whole
  recorded motion into its moving stretch, where a swing needs twelve
  reversals in a second; a joint could swing through the dwell, settle
  before the motion's end and raise nothing. A track whose motion asks
  nothing (every PD joint's logged reference rate 0 on all its rows)
  is now a dwell: a quiet stretch of its own, to one second after the
  motion's end, with the rules of rest. His case is in the tool's
  tests (the tilt swinging through 3 s of the dwell, quiet
  afterwards). The tool's results on the arm's twelve single-joint
  track logs did not change.
- **The cap rule did not match the sheet.** The sheet said that a
  joint at its cap pauses; the tool's flag needs 500 capped rows in
  one second of a moving stretch. The decision now reads every joint's
  three bound counts from the log and pauses on one update (the
  feedforward bound and the effort limit beside the feedback cap,
  which is more than he asked).
- **The off-reference exception was too wide** (any joint, any size).
  It is now the tilt alone, at most 5 degrees off (the tolerance the
  motion starts within), at rest in the dwell or after the motion. On
  the arm the tilt rested +1.5 and +2.6 degrees off after the motion
  with these gains and +4.1 with the table's; the other six joints at
  most 0.8 degree in their seven single-joint tracks. The simulation
  leaves the elbow 2.5 degrees short on arriving, so the elbow may
  pause the dwell run; the sheet says so. Every joint's signed error
  over the log's last second is printed with each decision.
- **The timing is read before the taught motion.** The hold's log row
  has 119 fields and the track's 148, so the dwell run is the arm's
  first with the full row. The decision judges the loop's timing on
  every run: at least 997 Hz, no interval over 5 periods, at most
  three over 1.5, reply to write at most 20 us on average and 200 us
  at the most. The arm's 53 reply-paced logs of sittings 13 to 18:
  999.71 to 1000.04 Hz, an interval over 1.5 ms in 9 logs (3 at most in
  one), over 5 ms only with a failed read, reply to write 4.8 us on
  average and 41 us at the most.
- **"The joints do not push hard" is withdrawn** from the sheet: a
  held arm is powered, its gravity compensation on and its feedback
  pushing back up to the cap.

Tests: the tool's own with six dwell cases; the 66 tests that use the
tool or the PD app on the development build, all passed; the
decision's rule in 74 cases; the script on the emulator's logs and on
two changed copies of the dwell log (one update at the pan's cap; the
tilt swinging in the dwell), each paused for the reason put in.

**His reading of the second version** (2026-12-10): the criteria
stand (the tilt alone up to 5 degrees, the elbow outside the
exception, one update at any of the three bounds, the timing limits as
triggers for review). Two corrections to the decision script, each
able to turn a pause into an allowed run at its threshold, both made:

- **The mean rate counted one interval too many:** the samples over
  the span of the feedback stamps, where the program divides the
  samples less one. 19 941 samples over 20.0006 s are 996.970 Hz and
  pause; the script had 997.020 and allowed. With the program's
  formula the 53 logs span 999.71 to 1000.04 Hz.
- **The tilt's 5 degrees were compared with the flag's text,** which
  has two decimals: 5.004 prints as `+5.00` and was allowed. The
  script now compares the tool's unrounded figure (`--json`); a
  changed copy of the dwell log with the tilt 5.004 degrees off pauses
  on the flag, one 4.996 degrees off does not, and both print `+5.00`.

The rule now has 89 cases.

The reviewer confirmed both corrections (89 of 89 cases) and the
sheet's third version; the owner gave the go.

### Sitting 19: all seven arm joints follow the taught motion (2026-12-10)

**Result:** the arm followed the taught motion with every arm joint
under its PD controller, twice, on the reply-paced loop at 1000 Hz. No
update reached a bound, no read failed, and no joint went faster than
0.83 rad/s (the stop is 2). The sheet's check paused after three of
the four runs; the reasons are below.

| Run | Outcome | Check |
|---|---|---|
| A1 hold, 20 s | Every joint within 0.2 degree of its release | Allowed |
| A2 home move and dwell | `DONE`; the elbow rests 4.04 degrees short | Pause: the elbow off its reference (the case the sheet left to the owner and the developer; they went on) |
| A3 taught motion | `DONE` | Pause: the pan swinging over 4 counts while it waited |
| A4 taught motion again | `DONE` | Pause: `rings` on the pan early in the home move and on the forearm twist in the motion |

A4 was made outside the sheet's condition (the repeat only on an
allowed A3), on the owner's decision, to see whether the pan's swing
repeats. It did not.

**The motion, largest error and rms in degrees (A3, A4):**

| Joint | Largest | Rms | Standing while its reference moved | Simulated, nominal friction |
|---|---|---|---|---|
| Pan | 1.02, 1.06 | 0.48, 0.48 | 0 s | 0.41 largest |
| Tilt | 4.15, 4.27 | 1.88, 1.70 | 3.80, 3.49 s | 4.75 largest, 1.90 rms |
| Twist | 1.22, 1.21 | 0.42, 0.42 | 0 s | 0.73 |
| Elbow | 3.83, 4.55 | 1.99, 1.91 | 2.28, 2.32 s | 2.51 largest, 1.03 rms |
| Forearm twist | 0.75, 0.72 | 0.17, 0.17 | 0 s | 0.51 |
| Wrist flex | 1.13, 1.05 | 0.45, 0.43 | 0.08, 0.07 s | 1.04 |
| Wrist rotation | 0.44, 0.43 | 0.14, 0.14 | 0 s | 0.65 |

**Timing:** 1000.03 Hz in A1 to A3 and 999.98 Hz in A4; largest
feedback interval 1.106 to 1.193 ms, and one of 1.603 ms in A4; reply
to write at most 4.9 us on average and 32 us at the most. The track's
148-field row costs nothing that shows.

**What the logs say about each pause:**

- **The elbow sticks and slips in the shared home move.** That move
  asks it for 20 degrees in 12.8 s (0.05 rad/s at most). It stands
  until feedback and feedforward together reach 0.7 to 0.8 Nm, then
  jumps 3 to 5 degrees in a quarter second (0.67 rad/s at the most),
  five times. At the end it rests 2.3 to 4.0 degrees short, held by
  its friction against up to 0.56 Nm of feedback. The simulation's
  sticky arm predicted 3.6 degrees.
- **The pan's swing in A3 is a code its reading skips.** The pan's
  servo never reports certain positions (in the log's counts -32, 32,
  160, 224 and so on, mostly 64 apart): there the reading steps by two
  counts. In A3 the pan was released on one, and the reading flipped
  across it 598 times, the joint moving over 4 counts (0.35 degree)
  for the whole wait. How the estimate passes this on is in the next
  section (the first account here, that every flip went through the
  damping term at 0.2 Nm, was wrong). In A1, A2 and A4 the pan
  was released 4 to 14 counts away and was quiet. Every joint's
  reading skips some codes (the pan twelve within the range swept
  here, the other six one to four); sitting 14's pan logs skip the
  same ones.
- **The pan's ring in A4** (22 reversals of the tracking error in one
  second, the error spanning 7 counts, about 12 Hz) is early in the
  home move, at a reference rate of 0.08 to 0.13 rad/s. The pan runs
  ahead of its reference there by 0.6 degree: its friction
  feedforward is larger than its friction (next point).
- **The forearm twist's ring in A4** is 16 reversals of the tracking
  error in the second from t=25.35 s, the error spanning 10 counts.
  The reference turns once in that second and the reading ten times
  over 33 counts (the checker's three-count test on each; the
  reviewer's recomputation, repeated here). The taught motion's turn
  is context and no explanation: the flag stands. A3's same second
  has 6 reversals of the error over 8 counts.

**Friction as the two tracks show it.** On the rows of the motion with
the reference faster than 0.1 rad/s, feedback plus feedforward by
direction (the two runs agree to 0.03 Nm):

| Joint | Feedforward's level now | Friction the motion shows | The feedback's share | While moving the joint |
|---|---|---|---|---|
| Pan | 0.1 Nm | 0.03 Nm | -0.06 Nm (it pushes back) | leads by 0.4 to 0.6 degree |
| Tilt | 0.2 | 0.69 | +0.50 | lags by 2.3 degrees |
| Twist | 0.1 | 0.05 | -0.05 (pushes back) | leads by 0.3 to 0.5 degree |
| Elbow | 0.2 | 0.41 to 0.44 | +0.21 to +0.24 | lags by 0.9 to 1.9 degrees |
| Forearm twist | 0.02 | 0.02 | 0 | on its reference |
| Wrist flex | 0.08 | 0.09 | +0.01 | on its reference |
| Wrist rotation | 0.05 | about 0.02 (home move only) | -0.03 | leads by 0.4 degree |

The tilt's 0.69 Nm is what sitting 18's load-following level gave in
this motion (0.05 Nm and a third of a 1.8 Nm gravity term, 0.64 Nm).
The two small joints set from simulation (0.02 and 0.08 Nm) are right.

**State.** Sitting 19 is over and archived (`near1k-s19-20261210/` in
the manifest). No sheet is cleared. Next: friction levels from this
table for a further all-joint sitting, and what to do about the
skipped codes, both to the reviewer first.

### Sitting 19's friction in the simulation, and its readings at two hysteresis widths (2026-12-10)

Offline, after the sitting. Nothing here ran on the arm and no
controller code changed.

**The plant.** The hidden taught case of `arm_track_sim_test` has a
further plant with the friction sitting 19's logs show (breakaway and
sliding, Nm): pan 0.05 and 0.03, twist 0.07 and 0.05, elbow 0.80 and
0.43, forearm twist 0.03 and 0.02, wrist flex 0.10 and 0.08, wrist
rotation 0.03 and 0.02; the tilt keeps its load plant. The sliding
figures are the motion's. The elbow's breakaway is what its slow home
move needed before it slipped. The breakaway of the pan, the twist and
the wrist rotation was not measured and is set a little over the
sliding figure.

**The set that ran, on that plant, against the arm** (largest error
and rms in the motion, degrees):

| Joint | The arm, A3 and A4 | Simulated |
|---|---|---|
| Pan | 1.02, 1.06 and 0.48 | 0.91 and 0.48 |
| Tilt | 4.15, 4.27 and 1.88, 1.70 | 4.69 and 1.98 |
| Twist | 1.22, 1.21 and 0.42 | 0.84 and 0.33 |
| Elbow | 3.83, 4.55 and 1.99, 1.91 | 4.34 and 1.72 |
| Forearm twist | 0.75, 0.72 and 0.17 | 0.52 and 0.12 |
| Wrist flex | 1.13, 1.05 and 0.45, 0.43 | 1.09 and 0.38 |
| Wrist rotation | 0.44, 0.43 and 0.14 | 0.43 and 0.11 |

The plant repeats the arm's motion errors on the pan, the tilt, the
elbow and the two wrist joints, and is somewhat better than the arm on
the twist and the forearm twist. Its elbow stands for 3.46 s (the arm:
2.3 s) and slips in the slow home move as the arm's did (4.5 degrees
behind at most, 1.5 degrees short at the arrival; the arm rested 2.3
to 4.0 degrees short).

**The levels from sitting 19's table** (pan 0.03, tilt 0.45 fixed,
twist 0.03, elbow 0.4, wrist rotation 0.02 Nm; the forearm twist's
0.02 and the wrist flex's 0.08 as they are; gains, caps and limits
unchanged), on the same plant:

| Joint | The set that ran | With the levels |
|---|---|---|
| Pan | 0.91 and 0.48 | 0.27 and 0.08 |
| Tilt | 4.69 and 1.98, standing 4.0 s | 3.09 and 1.37, standing 3.3 s |
| Twist | 0.84 and 0.33 | 0.48 and 0.17 |
| Elbow | 4.34 and 1.72, standing 3.5 s | 2.89 and 1.04, standing 2.4 s |
| Forearm twist | 0.52 and 0.12 | 0.49 and 0.12 |
| Wrist flex | 1.09 and 0.38 | 1.02 and 0.38 |
| Wrist rotation | 0.43 and 0.11 | 0.20 and 0.11 |
| The hand | 38.4 and 15.6 mm | 26.3 and 10.3 mm |

No bound acts in either run, both end `DONE`, and the fastest joint
stays under 1.0 rad/s. With the levels the elbow rests 2.0 degrees off
after the motion (0.5 degree with the set that ran), and its slow home
move is hardly better (3.0 degrees behind at most, 1.2 degrees short
at the arrival): the level does not remove the slipping.

**If the friction is not what one sitting showed** (the levels on
other plants; every run ends `DONE` with no bound acting unless said):

| Plant | Elbow, largest and rms | Tilt | Note |
|---|---|---|---|
| Sitting 19's at half | 2.70 and 1.35 | 1.42 and 0.67 | the elbow now leads; the set that ran has 1.55 and 0.45 there |
| Next to no friction | 5.37 and 2.69 | 3.18 and 1.65 | the elbow leads and reaches 1.2 rad/s (the stop is 2) |
| The earlier nominal plant | 2.20 and 1.15 | 3.19 and 1.25 | |
| Sitting 19's, released on the first frame | 2.90 and 1.12 | 2.43 and 1.20 | |
| Sitting 19's at one and a half | no motion | no motion | see below |

- **The elbow's level is the one that costs if it is too high:** on an
  elbow with half the friction the 0.4 Nm doubles its error against
  the 0.2 Nm that ran. Sitting 19's two runs agree on 0.41 to 0.44 Nm,
  on one day.
- **At one and a half times the friction the motion does not start,
  with either set.** The elbow's breakaway is then 1.2 Nm, over what
  the slow home move brings up. With the set that ran the elbow's
  feedback sits at its cap and the stall watch ends the track in the
  home move, 8.8 degrees behind; with the levels the elbow is 6.4
  degrees short at the arrival (`NOT ARRIVED`). Both are powered
  holds. On the arm the elbow slipped at 0.7 to 0.83 Nm applied and
  rested up to 4.0 degrees short, against a tolerance of 5.

**The readings at two hysteresis widths.** Each run's recorded
readings went through the velocity estimate offline
(`JointPd`'s lines, ported), at the width the runs had (1.01 counts)
and at 2.02 counts. At the runs' width the port gives the logged
estimate within 0.0004 rad/s on every joint of the four logs. This is
open loop: the readings are those the arm gave with the first width.

- **How A3's swing passes through the estimate.** The hysteresis
  keeps its held position within 1.01 counts of the reading on either
  side, so its band can take a reading that alternates between two
  values two counts apart. After the engagement the reading stepped by
  two counts 521 times and by one count 245 times; the held position
  moved in 55 of those updates (8 to 32 a second): 28 two-count steps
  (17 ending at -33, 11 at -31) and 27 one-count steps that reached
  -34 or -30. Where the held position sits depends on the readings
  before, so the kicks are not the outer readings' alone. Those 55
  updates are the damping term's kicks of up to 0.2 Nm. The steps that
  are held reach the damping term through the residual path, at 16 mNm
  rms against 3 to 9 mNm for the one-count flicker of A2's and A4's
  waits; the proportional term steps by 25 mNm with them, against 12
  mNm. The pan's friction is about 0.03 Nm. What starts the swing is
  not established by the replay; that a two-count step doubles the
  small terms on the joint with the least friction is what the logs
  show.
- **A3's pan at two counts' width, same readings:** the held position
  moves in one update of the wait and the damping term's swing falls
  from 0.42 to 0.21 Nm peak to peak (36 to 19 mNm rms), all of it by
  the residual path. Whether the joint would then have stayed within
  the two readings is a closed-loop question the replay cannot answer.
- **At rest elsewhere** (every joint, the four runs) the two widths
  give the same rms within 2 mNm.
- **In the motion** the two estimates are the same where a joint moves
  one way (the home move) and differ by up to 0.03 rad/s rms in the
  taught motion, single updates by up to 0.7 rad/s.

The simulation's readings skip no codes, so neither the pan's swing
nor A4's ring is in these runs. Outputs: the scratch directory's
`s19/an/` (`sim-final/`, `replay_hyst.txt`, `replay_paths.txt`,
`replay_paths2.txt`).

### The reviewer's reading of sitting 19, and the elbow's level alone (2026-12-10)

He read the two notes, the saved decisions and the simulation outputs
offline, reran the pan's replay and recomputed the forearm twist's
flagged second. **Sitting 19 demonstrated tracking of the taught
motion by all seven joints at nearly 1 kHz**, and both pauses were
earned. A4 stays in the record as an exploratory repeat after A3's
pause: its completion does not change A3's decision.

**Corrections, each repeated here and found as he says** (the two
sections above carry them now):

- **The pan's 55 kicks** are 28 two-count steps and 27 one-count
  steps, not the outer readings' alone.
- **The forearm twist's ring** is the tracking error's (16 reversals
  over 10 counts), with the reading turning ten times over 33 counts
  and the reference once. **`rings` stays a pause**, also in a second
  in which the reference reverses.
- **The levels are feedforward settings inferred from this motion,**
  not measured friction: the torque averages by direction carry the
  model's error, and the wrist rotation's figure is the home move's,
  one direction. The claim made with them, that each level is at or
  under what both the motion and the home move show, was wrong: the
  slow home move shows 0.01 Nm on the pan, 0.00 Nm on the twist and
  0.015 to 0.017 Nm on the wrist rotation, under the 0.03, 0.03 and
  0.02 Nm proposed.
- **`NOT ARRIVED` is plausible, with limited margin,** no more: the
  elbow arrived 4.04, 2.90 and 2.29 degrees short in three runs of
  three, and the simulation that did not arrive was made stickier on
  purpose.

**What he recommends for the next study:**

- **Keep the gains and the 1.01-count hysteresis.** The pan's, the
  tilt's, the twist's and the wrist rotation's levels are reasonable
  candidates for a staged comparison on the arm.
- **Screen the elbow's level by itself:** 0.2, 0.3 and 0.4 Nm with the
  other joints' levels held (below). Its gain stays for this
  comparison; the friction term is zero at a resting reference, so a
  better motion need not improve the dwell.
- **Keep the arrival's 5 degrees and the elbow's 2 degree pause at
  rest.** If the elbow's rest error persists, that is a separate
  reason to study its gain.
- **Skipped codes:** before any wider band, a simulated encoder that
  skips codes, in closed loop, the release varied around the gap, at
  rest and with a moving reference. Independent of the levels.

**The elbow's level alone** (the hidden taught case's `f-` runs; the
other joints at 0.03, 0.45, 0.03, 0.02, 0.08 and 0.02 Nm; the elbow's
largest error and rms in the motion, degrees):

| Plant | 0.2 Nm | 0.3 Nm | 0.4 Nm |
|---|---|---|---|
| Sitting 19's | 4.37 and 1.71 | 3.65 and 1.31 | 2.89 and 1.04 |
| the same: standing, and off at the end | 3.5 s, 0.50 | 3.2 s, 1.62 | 2.4 s, 2.02 |
| the same: the hand, largest and rms | 24.1 and 9.4 mm | 22.6 and 8.3 mm | 26.3 and 10.3 mm |
| Sitting 19's at half | 1.42 and 0.45 | 1.55 and 0.68 | 2.70 and 1.35 |
| Next to no friction | 2.93 and 1.31 | 4.14 and 2.00 | 5.37 and 2.69 |
| Sitting 19's, from the first frame | 4.42 and 1.77, end 0.34 | 3.51 and 1.34, end 1.60 | 2.90 and 1.12, end 2.01 |
| Sitting 19's at one and a half | no motion | no motion | no motion |

- **In the motion the higher level is better on sitting 19's plant and
  worse on a lighter one,** in steps: 0.3 Nm takes over half of what
  0.4 Nm gains (rms 1.71, 1.31, 1.04) and about a quarter of what it
  costs at half the friction (0.45, 0.68, 1.35).
- **After the motion the higher level rests farther off** (0.5, 1.6,
  2.0 degrees): at 0.4 Nm the simulated elbow is at the 2 degrees at
  which the check pauses. The arm's elbow ended 0.63 and 0.27 degree
  off in A3 and A4 at 0.2 Nm.
- **The hand is best at 0.3 Nm on sitting 19's plant.**
- **At one and a half times the friction no level starts the motion**
  (`NOT ARRIVED` with the elbow 5.1, 6.3 and 6.4 degrees short).

Every other run ends `DONE` with no bound acting. The choice of the
elbow's level for the arm is open and is the owner's.

**State.** No sheet is cleared. Open: the owner's choice of the
elbow's level and a staged sheet for the levels; the skipped-code
study in simulation.

### A simulated encoder that skips codes, in closed loop (2026-12-10)

The reviewer's study before any wider velocity hysteresis: the pan
under its PD at 1 kHz with an encoder that skips codes, the release
varied around the gap, at rest and with a moving reference. Simulation
only (`tests/integration/skipped_code_sim_test.cpp`, hidden cases;
tables in the scratch directory's `s20/skip/`, 46 tables, run twice
with the same figures). **The simulation does not reproduce the swing
of sitting 19's A3 as a motion of the joint.**

**The model.**

- **The encoder is assumed:** a reading is the nearest whole count;
  where that count is a skipped one (every 64th, from 32) the reading
  is the neighbour on the position's side of the skipped code's
  centre. The logs show only that such a code never appears and that
  the reading steps by two counts there.
- **The plant** is the single-joint simulation's arm, upright (the
  pan's axis vertical, no gravity load on it), rigid: dry friction
  that sticks (breakaway and sliding 0.05 and 0.03 Nm; also none, and
  0.12 and 0.08 Nm), rotor 0.02 kg m^2 (also 0.005 and 0.05), one
  cycle of dead time. No backlash, no gear compliance.
- **The controller** is the pan's of the sittings (8 Nm/rad, 0.375
  Nm s/rad, cap 1 Nm), the hysteresis off, at 1.01 counts and at 2.02.
- **Something has to excite a simulation at rest.** Tried, one at a
  time: nothing, a release speed (0.02 and 0.05 rad/s), Gaussian noise
  on the position before the reading (0.3 count), a one-count flicker,
  a torque pulse (0.1 Nm for 10 ms).

**At rest** (5 s after the release, the release swept from 3 counts
below to 3 above a skipped code and, as the control, an ordinary one,
in quarter counts: 4050 runs):

- **The joint swings in none.** The true position stays within 0.7
  count in every run with friction (1.5 without, a drift).
- **The reading alone can look like a swing,** and only with the
  Gaussian noise, and only on the skipped code: there noise and the
  two-count step spread the reading over 3 counts, which is the
  checker's reversal. Releases flagged, of 25:

| Plant | No hysteresis | 1.01 counts | 2.02 counts | Ordinary code, any width |
|---|---|---|---|---|
| Friction 0.05 and 0.03 Nm | 12 | 2 | 2 | 0 |
| No friction | 12 | 12 | 12 | 0 |
| Friction 0.12 and 0.08 Nm | 7 | 2 | 2 | 0 |
| Rotor 0.005, 0.05 | 12, 9 | 3, 2 | 2, 2 | 0 |

- **With hysteresis and friction the flags sit within 0.75 count of
  the skipped code's centre.**
- **The feedback's swing on the skipped code** (friction 0.05 and
  0.03 Nm, noise): over the seven releases within 0.75 count of the
  code's centre the median peak to peak is 0.50 Nm without hysteresis,
  0.25 Nm at 1.01 counts and 0.09 Nm at 2.02; on the ordinary code
  0.40, 0.07 and 0.07 Nm. The figures first reported (0.51, 0.36 and
  0.09 Nm) are medians over the releases whose reading reversed in
  every sampled second: five without hysteresis, one release at each
  of the two widths (the reviewer's qualification). One seed, so the
  rerun shows that these cases repeat and no more.
- **The arm showed more than this model does:** its reading went over
  4 counts (the simulation's never over 3) and its damping term kicked
  with the held position moving, which in this model would need the
  joint itself to move.

**With a moving reference** (ramps of 0.01 to 0.3 rad/s across three
skipped codes, and a move that turns on one: 648 runs): no ring in
any. The most reversals in a second are 3 against the flag's 12. The
rms of the tracking error is the same with and without skipped codes
within 0.11 count. Its largest value is not: it differs by up to 1.9
counts (10.4 against 8.5 on the stickier plant with noise in the
slowest ramp, at 1.01 and at 2.02 counts alike). The feedback's peaks
are higher with skipped codes (0.47 against 0.34 Nm in one ramp).
Between the widths 1.01 and 2.02 the rms differs by 0.02 count at
most and the largest error by 0.6 count.

**What the wider band costs** (a step of 57 counts, a load of 0.2 Nm
taken away, and the corner with twice the gains and 5 ms more dead
time; no skipped code; 36 cases at each width). Small, and not all one
way. The first account here (overshoot within 0.4 count, settling
within 0.45 s, 2.02 the earlier) held for the step alone; the
reviewer's reading of the load cases corrected it.

- **Overshoot, 2.02 against 1.01 counts:** lower in 31 cases (by 0.28
  count at most), equal in 4, higher in one: 5.94 against 5.04 counts
  after the load is taken away (friction, rotor 0.05, no noise).
- **Settling to within one count of the last reading:** earlier in 23
  cases, the same in 10, later in 3 (by 0.09 s at most). The largest
  gain is 0.34 s against 3.93 s (the load, friction, rotor 0.02,
  noise).
- **Settling to within one count of the reference** is another
  matter: with friction the joint may rest more than a count off, and
  then this never happens (5, 5 and 6 of the 36 cases without
  hysteresis, at 1.01 and at 2.02). In the case of the largest gain
  above the wider band never gets there (it rests 1.94 counts off,
  1.87 at 1.01). In one corner case it gets there 0.97 s later (6.00
  against 5.03 s; rotor 0.05, friction, noise), in another 0.59 s
  earlier.
- **Every corner run settles.**

**What this says and does not say.**

- The wider band costs little in these cases (one overshoot higher by
  0.9 count) and lowers the torque swing on a reading that flips across a skipped code. It does
  not take the flag away: 2 of 25 releases are flagged at either
  width on the plant with friction.
- **The reviewer's reading: the study supports keeping 1.01 counts
  for sitting 20.** He takes the nearest-neighbour encoder as a
  reasonable first hypothesis and names the next observation worth
  having: the raw position register together with an independent
  measurement of the pan's or the link's motion in a flagged hold,
  to tell a transition of the measurement from a motion of the joint
  before a sticking encoder model, backlash in the plant, or a wider
  band on the arm.
- It is no evidence that the wider band stops the arm's swing: the
  simulation never has that swing. The likely missing part is in the
  plant (a rigid joint cannot move inside its gear's play), but that
  is a guess; the encoder model and the white noise are assumptions
  too.
- One noise seed per run, a 3 s window, and only the pan under a
  controller.

### A sheet for the staged friction levels, and who decides after a pause (2026-12-10)

**The owner's decisions after the reviewer's reading of sitting 19.**

- **The elbow's level is staged:** a track with the elbow at 0.2 Nm,
  then one at 0.3 Nm. 0.4 Nm is not run.
- **The tilt's level is fixed at 0.45 Nm;** the pan and the twist get
  0.03 Nm, the wrist rotation 0.02 Nm; the forearm twist (0.02) and
  the wrist flex (0.08) stay.
- **Gains, caps and the 1.01-count hysteresis stay.**

**The sheet** (sitting 20, four runs with sitting 19's posture, motion,
program and check): a hold (B1), the home move and dwell with the new
levels (B2), the taught motion with them (B3), the taught motion with
the elbow at 0.3 Nm (B4). The three new commands ran on the emulator
and each log passes the check.

**The reviewer's reading of the sheet.**

- **He confirms the staged settings and the four runs.** B4 against B3
  is the same day's comparison; B3 beside sitting 19's tracks is a
  comparison across sittings; a fifth run is unnecessary.
- **A correction:** the sheet said no bound acted in the simulations.
  At one and a half times the friction the elbow's feedback sat at its
  cap in 402 updates with B2's and B3's settings (5.08 degrees short
  at the arrival) and in none with B4's (6.31 degrees short). The
  statement holds for sitting 19 and the simulated runs of the table.
- **He asked for a narrow rule after a pause:** B2 only on an allowed
  B1; B3 on an allowed B2, or after a pause whose one reason is the
  elbow's quiet rest error of at most 5 degrees (unrounded) on a
  documented decision; B4 only on an allowed B3; a swing or a ring
  ends the sitting.

**The owner does not adopt that rule.** He finds it too narrow and
keeps the decision after a pause his. The sheet's third version
carries his rule and prints the reviewer's beside it; the difference
is put to the reviewer and is not settled here.

- **The owner's rule:** after a pause he decides, once the log is read
  to him, if the run completed, the log's check passed, no bound, read
  or timing limit is involved, and every reason is a flag of three
  kinds (a joint resting off its reference, a swing at rest, a ring).
  Everything else ends the sitting.
- **What he gets for the decision:** for every flag its joint, its
  length, reversals per second, the spans of the error, the reading
  and the feedback torque, and whether it grew; sitting 19's figures
  beside them (the pan in A3: the whole wait, 14 to 19 reversals a
  second, the reading over 4 counts, the feedback over up to 0.47 Nm);
  and a recommendation.
- **A script for the reviewer's middle step exists** (the scratch
  directory's `s20/b2_to_b3.py`, around the unchanged check, 31 cases
  of the rule). The third version does not use it.

**State.** No sheet is cleared. Open: the reviewer's answer on the rule
after a pause and on the skipped-code study; the owner's go.

**The reviewer's answer (2026-12-10).** He accepts the third version
as the record of the owner's decision procedure: the owner decides
whether each powered run starts, after an allowed run as well (one
change of wording, made in a fourth version). His recommendation
stands beside it: an allowed B3 before B4 raises the elbow's level,
and no permissible size or length of a swing derived from sitting 19
(one flagged wait and two flagged seconds of motion establish none).
The fourth version therefore prints sitting 19's figures for
comparison only. The 1.01-count band and the two swing checks stay
unchanged for sitting 20.

**State.** The owner confirmed the fourth version and it is the
sheet for sitting 20. The reviewer verified it and the corrected
study figures from the saved tables and closed both items. The go is
the owner's.

### Sitting 20: the friction levels on the arm, the elbow's in two stages (2026-12-10)

Six powered runs, five on the sheet's fourth version and one after
the sitting's end, the owner deciding each start. **Every track completed, the four joints with new levels
follow the taught motion with a half to a third of sitting 19's
error, and the elbow's higher level lowered its error in two runs
against one of the same day.** No update at any bound in any run.

| Run | End | The check | What it showed |
|---|---|---|---|
| Probe | clean | | 1000.04 Hz, largest period 1.187 ms |
| B1 hold | operator | Pause: `swinging-at-rest` | The pan and the upper-arm twist swing together for 6.5 s, then stop |
| B1 once more | window | Allowed | Quiet for 20 s |
| B2 home move, dwell | `DONE` | Pause: the elbow at rest 2.42 degrees off | The pause the sheet expected |
| B3 taught motion, elbow 0.2 Nm | `DONE` | Pause: `rings`, the forearm twist | 13 reversals in one second, the flag at 12 |
| B4 taught motion, elbow 0.3 Nm | `DONE` | Pause: one failed read | No flag; the read failed at rest after the motion |
| Second probe | clean | | No failed read; 3 overruns, largest period 2.435 ms |
| B4 once more | `DONE` | Pause: `rings`, the forearm twist | 12 reversals in one second; no failed read |

**Outside the sheet, on the owner's decision:** B1 was repeated (the
sheet plans no repeat); B4 followed a paused B3 against the
reviewer's standing recommendation, which was repeated to him; and
B4 was run once more after he had closed the sitting, to have a
second run at the elbow's new level. The sheet ends a sitting on a
failed read, so that run was made behind a second torque-off probe
(no failed read), as sitting 19's sheet had allowed.

**The pan's swing in B1.**

- **Its size:** from 1.1 s after the release for 6.5 s, the reading
  over 6 to 8 counts (0.5 to 0.7 degree) at 13 to 23 reversals a
  second, the feedback over 0.57 to 0.70 Nm. The upper-arm twist swung
  with it over 4 counts (0.31 to 0.35 Nm). Both stopped by themselves
  and were quiet for the last 10 s. Larger than sitting 19's A3 (4
  counts, the pan alone).
- **The settings are sitting 19's A1,** which was quiet: no level of
  this sitting is involved.
- **The release:** at -29 counts, 3 from the code -32 the pan's
  reading skips; the swing crossed it. The repeat was released at +21
  counts, 11 from the next skipped code, and was quiet. B2, B3 and B4
  were released at -27, -51 and +15 counts and were quiet in the wait.
- **The count so far:** the pan swung in the two releases on or within
  3 counts of a skipped code (A3, B1) and in none of the seven
  releases 4 or more counts away. What starts it is still not
  established.

**The taught motion, largest error and rms over the motion, degrees.**
B4 and its repeat beside B3 are the same day with the elbow's level
alone changed; all beside A3 and A4 are a comparison across sittings.

| Joint | A3 | A4 | B3 | B4 | B4 again |
|---|---|---|---|---|---|
| Pan (0.1 to 0.03 Nm) | 1.02 and 0.48 | 1.06 and 0.48 | 0.43 and 0.15 | 0.47 and 0.15 | 0.43 and 0.15 |
| Tilt (0.2 to 0.45 Nm) | 4.15 and 1.88 | 4.27 and 1.70 | 4.08 and 1.16 | 2.91 and 1.05 | 3.44 and 1.14 |
| Twist (0.1 to 0.03 Nm) | 1.22 and 0.42 | 1.21 and 0.42 | 0.68 and 0.21 | 0.61 and 0.19 | 0.67 and 0.21 |
| Elbow (0.2 Nm; 0.3 in B4) | 3.83 and 1.99 | 4.55 and 1.91 | 4.83 and 2.11 | 3.64 and 1.43 | 3.49 and 1.38 |
| Forearm twist (unchanged) | 0.75 and 0.17 | 0.72 and 0.17 | 0.64 and 0.17 | 0.73 and 0.17 | 0.66 and 0.17 |
| Wrist flex (unchanged) | 1.13 and 0.45 | 1.05 and 0.43 | 1.06 and 0.43 | 1.18 and 0.42 | 1.06 and 0.47 |
| Wrist rotation (0.05 to 0.02 Nm) | 0.44 and 0.14 | 0.43 and 0.14 | 0.26 and 0.06 | 0.22 and 0.05 | 0.26 and 0.06 |

- **What the feedback still adds while the reference moves** (faster
  than 0.1 rad/s, half the difference by direction): the pan -0.06 Nm
  in sitting 19 and 0.00 now; the twist -0.05 and +0.02; the tilt
  +0.50 and +0.22 to +0.26; the elbow +0.22 in B3 and +0.16 and +0.15
  in B4 and its repeat.
- **The tilt's remainder is one-sided:** lifting, its feedback adds
  0.38 to 0.45 Nm; lowering, 0.06 to 0.11 Nm. A fixed level cannot
  take both.
- **The tilt differs from run to run with the same settings** (4.08,
  2.91 and 3.44 degrees at the most in B3, B4 and its repeat): that is
  the spread of one run to the next, and the elbow's gain has to be
  read with it.

**The elbow, B3 beside B4 and its repeat.**

| | B3, 0.2 Nm | B4, 0.3 Nm | B4 again, 0.3 Nm | Simulated, 0.2 and 0.3 Nm |
|---|---|---|---|---|
| Rms over the motion | 2.11 | 1.43 | 1.38 | 1.71 and 1.31 |
| Largest in the motion | 4.83 | 3.64 | 3.49 | 4.37 and 3.65 |
| Standing while its reference moved | 2.67 s | 2.13 s | 1.78 s | 3.5 and 3.2 s |
| Off at the end | 0.62 | 1.14 | 0.97 | 0.50 and 1.62 |
| Short on arriving | 4.75 | 2.11 | 2.11 | 1.79 and 1.53 |
| In the home move, at the most | 4.83 | 4.14 | 3.79 | |

- **The direction is the simulation's, and the repeat agrees with
  B4:** the higher level lowers the error in the motion (rms 1.43 and
  1.38 against 1.91 to 2.11 in the three runs at 0.2 Nm, sitting 19's
  two included) and leaves the elbow about a degree off at the end
  (under the check's 2 degrees).
- **The arrival varies more than the level explains:** 2.37 degrees
  short in B2 and 4.75 in B3 with the same settings, 0.25 degree
  inside `NOT ARRIVED`; 2.11 in both runs at 0.3 Nm. Two runs at the
  new level do not separate the level from that spread.

**The flags in the tracks.**

- **The forearm twist's ring sits at the flag's level.** Reversals of
  its error in the worst second, always 5.5 to 6.2 s into the motion:
  8 (A3), 16 (A4), 13 (B3), 11 (B4), 12 (B4 again), the flag at 12. In B3 the error
  spans 6 counts and the feedback 0.31 Nm; it does not grow.
- **The pan's small tremor near the end of its sweep,** which the
  owner saw in B3, is under the flag: 9 reversals a second over 8
  counts, against 8 to 10 over 14 counts in sitting 19.

**B4's failed read.** One bounded read timed out at t=36.67 s, 2.7 s
after the motion's end, the arm at rest: one feedback interval of
6.027 ms, the loop recovered in the next cycle, no joint's reading
changed by more than a count and no torque moved. The motion itself
has no long interval. It is the sitting's only failed read; the cause
is not known. The second probe (60 s, torque off) and the repeat of
B4 had none; that probe counts 3 overruns with a largest period of
2.435 ms, where the first probe had none (1.187 ms).

**State.** Sitting 20 is over and archived (`near1k-s20-20261210/` in
the manifest, 12 files). Open: the reviewer's reading; whether the levels become
the settings; the elbow's level and its arrival; the pan's swing on a
skipped code.

### Closing work: the check in the repository, baselines, loop rates and a simulated push (2026-12-10)

The owner wants to conclude the study with three things: the check
scripts in the repository, a comparison of the tracking with baselines,
and a look at how the arm reacts when it is pushed while it moves. He
holds that no further change of a friction level would act on what is
left (the elbow's sticking, the tilt's one-sided remainder while it
lifts, the forearm twist's ring), and so do I. Nothing here ran on the
arm.

**The check between two runs** is `tools/pd_between.py` now, with its 89
rule cases as the regression `pd_between_regressions`. On sitting 20's
six logs it prints what the scratch script printed, byte for byte.

**Baselines from recorded runs.** The same taught motion was replayed by
the servos' own position mode at 100 Hz on 2026-09-01 (`x7_follow`, its
reference the same file behind a 5 Hz low-pass). Tracking error against
each run's own reference at the same instant, largest and rms over the
motion [deg]:

| Joint | 100 Hz position mode | 1 kHz PD, sitting 19 (A4) | 1 kHz PD with the levels (B4) | B4 again |
|---|---|---|---|---|
| Shoulder pan | 1.95 / 0.69 | 1.06 / 0.48 | 0.47 / 0.15 | 0.43 / 0.15 |
| Shoulder tilt | 2.80 / 1.13 | 4.27 / 1.71 | 2.91 / 1.04 | 3.44 / 1.13 |
| Upper-arm twist | 1.47 / 0.43 | 1.21 / 0.42 | 0.61 / 0.19 | 0.67 / 0.21 |
| Elbow | 5.73 / 2.76 | 4.55 / 1.92 | 3.64 / 1.42 | 3.49 / 1.37 |
| Forearm twist | 1.20 / 0.30 | 0.72 / 0.17 | 0.73 / 0.18 | 0.66 / 0.17 |
| Wrist flex | 2.51 / 0.72 | 1.05 / 0.43 | 1.18 / 0.42 | 1.06 / 0.46 |
| Wrist rotation | 0.37 / 0.08 | 0.43 / 0.14 | 0.22 / 0.05 | 0.23 / 0.06 |

- **Corrected after the reviewer's reading (2026-12-10).** The first
  table took the PD's first 14.04 s of tracking rows, which holds the
  0.20 s of rest frames before the motion and leaves out the motion's
  last 0.20 s. The table above is over the motion's own 14.04 s in
  every run (`compare2.py`); eight cells moved, by 0.03 degree at most.
- **What the table carries:** on this motion both B4 runs followed the
  elbow more closely than the position-mode run, in the largest error
  and in the rms. The tilt is mixed: its rms is the same within a
  tenth of a degree and its largest error is higher in both B4 runs.
  The PD's rms is the smaller one on the other five joints. The runs
  are three months apart and the two references smooth the same file
  differently, so a few tenths of a degree decide nothing, and the
  comparison does not isolate the loop rate: the controllers differ in
  everything.
- **Position mode's error is mostly a delay.** Fitted joint by joint
  against the run's own reference, the delay that leaves the smallest
  rms is 50 to 70 ms (pan 50, twist 55, elbow 65, forearm twist 50,
  wrist flex 65, tilt and wrist rotation 70). One delay for all seven
  joints, 60 ms, leaves 0.15 (pan), 0.21 (twist), 0.09 (forearm twist),
  0.24 (wrist flex) and 0.06 degree (wrist rotation) of rms, and 1.10
  and 2.66 degrees on the tilt and the elbow (they rest 1.4 and 2.8
  degrees off at the end). A fit per joint does not show that the
  whole arm followed one delayed path; the common delay is the figure
  for that.
- **The PD's error on the five lighter joints is not a delay:** fitted
  the same way their best delay is 0 to 10 ms and leaves the rms where
  it was. On the tilt and the elbow of B4 and B4 again a delay of 80
  ms or more takes a quarter of the rms at most.
- **Host-side computed torque at 100 and 200 Hz** (`x7_track`, the
  campaign of 2026-11-13, excursion scale 0.6) is no tracking baseline:
  its three runs are 2 s windows in a saturated oscillation, 1.5 to 4.6
  degrees rms on every joint, the ones whose reference stands included.
- **Current-based position mode** has no run of this motion. On four
  other taught motions (2026-08-28 and 2026-09-01) it tracked the wrist
  and forearm joints better than position mode on all four and the tilt
  worse on all four (1.2 to 5.3 degrees rms against 0.6 to 2.3).
  A fresh run of this motion followed the same evening (the baseline
  sitting below).

**The same controller at lower loop rates, in simulation** (the hidden
taught case, sitting 20's settings on sitting 19's friction; the period
of the loop, its dead time of one cycle and its feedback gaps scale,
every controller time stays in seconds). Largest and rms error [deg]:

| Joint | 1000 Hz | 500 Hz | 200 Hz | 100 Hz |
|---|---|---|---|---|
| Shoulder pan | 0.26 / 0.09 | 0.25 / 0.08 | 0.36 / 0.10 | 0.53 / 0.12 |
| Shoulder tilt | 2.40 / 1.01 | 2.32 / 1.03 | 2.30 / 1.01 | 3.47 / 1.16 |
| Upper-arm twist | 0.48 / 0.18 | 0.39 / 0.17 | 0.47 / 0.17 | 0.45 / 0.16 |
| Elbow | 3.65 / 1.31 | 3.70 / 1.32 | 3.74 / 1.40 | 4.48 / 1.82 |
| Forearm twist | 0.49 / 0.12 | 0.50 / 0.12 | 0.51 / 0.12 | 0.63 / 0.14 |
| Wrist flex | 1.02 / 0.38 | 1.06 / 0.38 | 1.11 / 0.38 | 1.29 / 0.38 |
| Wrist rotation | 0.20 / 0.11 | 0.17 / 0.09 | 0.30 / 0.10 | 0.21 / 0.10 |

- **With a rotor inertia of 0.02 kg m^2 every rate completes,** without a
  ring (5 reversals at most) or a capped update; 100 Hz costs the elbow
  half a degree of rms.
- **With 0.005 kg m^2 100 Hz is unstable:** four joints ring (the pan and
  the twist 19 reversals in a second), the twist is up to 19.7 degrees
  off and trips the 2 rad/s stop. 500 and 200 Hz complete there. Halving
  the damping at 100 Hz passes with 11 reversals, one under the flag.
- **What it does not say:** the simulation reproduces neither the
  forearm twist's ring nor the pan's swing of the arm at 1 kHz, so it is
  more forgiving than the arm, and at 5 and 10 ms the 3 ms velocity
  low-pass filters next to nothing.

**A push at the hand, in simulation** (hidden case `[arm_track_push]`,
264 runs: one force at the hand, 1 to 12 N, sideways, down, up or along
the reach; in the home move, twice in the motion, and at rest after it;
rise 0.2 s, hold 1 s, released over 0.3 or 0.01 s; each against the same
run without the push). The force enters as joint torques (the Jacobian's
transpose), since the simulator's link force refuses joint friction.

| Force | What happens |
|---|---|
| 1 N | The hand gives 26 to 48 mm sideways or vertically while the arm moves (30 mm sideways at rest, next to nothing vertically at rest: friction holds). No feedback at its cap, no joint faster than without the push. |
| 2 N | 55 to 80 mm at the release, sideways or vertically while the arm moves. Sideways the pan's feedback is at its 1 Nm cap for 0.14 to 0.46 s (the hand calculation: 2.4 to 2.8 N on a lever of 0.36 to 0.42 m); upward the elbow's, for 0.21 to 0.65 s. One run of 36 reaches 2 rad/s: the elbow catching up after an upward push in the motion. |
| 3 N | Sideways, in the motion or the home move, the pan is overpowered and the loss watch ends the track 0.9 to 1.0 s after the onset, the hand 31 to 51 cm away by then (in one of the five cases the 2 rad/s stop comes first, after 0.38 s). Downward in the motion the stall watch ends it. At rest after the motion no watch runs: the pan is carried 39 degrees and its return trips the 2 rad/s stop. |
| 5 N | The 2 rad/s stop in 10 of the 18 directions and moments, 0.20 to 0.63 s after the onset, before any watch. |
| 8 and 12 N | The 2 rad/s stop in all 18, 0.13 to 0.98 s after the onset. |

- **The hand's stiffness** under a light push is 0.023 to 0.062 N/mm
  across the reach (about 0.03 by gain and lever) and 3 to 13 times
  that along the reach.
- **How fast the hand lets go changes two cells of the grid only,** and
  in one of them the slow release is the one that trips the stop.
- **At half the friction and at next to none** the sideways thresholds
  in the motion are the same (cap 2 N, loss 3 N, stop 5 N).
- **No push run rings** (6 reversals at most after a release).
- **What stands behind a stop on the arm:** the program's shutdown, the
  arm limp.

**The planned runs themselves, simulated after the reviewer's reading**
(230 runs, `~/rtctrl-dev-scratch/closing/push2/`). The first grid's
rest push stood in the motion's last posture and its moving pushes
were single ones 7.5 and 9.5 s into the motion; the sheet's runs are a
hold from the upright release posture and two pushes in one track, the
first 3 s into the motion.

| Hand travel in the upright hold | Sideways | Downward | Upward | Along the reach |
|---|---|---|---|---|
| Force for 30 mm | 0.76 N | 1.97 N | 2.33 N | 4.13 N |
| Force for 50 mm | 1.21 N | 2.30 N | 2.50 N | not reached at 5 N |

- **Downward the hand meets a wall:** 2.7 mm at 1.8 N, 17.5 mm at 1.9
  N, 36 mm at 2 N, 80 mm at 3 N with the elbow at its cap. The joints
  do not come back after the release. A push judged by the hand's
  travel is therefore not bounded in force in that direction, which is
  the reviewer's objection to the sheet.
- **In the hold no stop fires at 3 N or less** on sitting 19's
  friction; at 4 N sideways the 30 degree stop, at 4 N down or up the 2
  rad/s stop on the return. On next to no friction a 3 N push trips a
  stop.
- **In the track the two-push sequence completes up to 2 N** (a cap
  from 2 N); at 3 N the first push ends the track (loss, or the 2
  rad/s stop for the push against the other side). Even 0.5 N adds 22
  to 38 mm to the hand's path, and the motion's own travel in a push's
  window (93 to 163 mm) hides it from the eye.

**State.** A sheet for a pushed hold and a pushed track went to the
owner and the reviewer; the reviewer would hold both runs as written
(the push's force is not bounded by its travel) and names a
force-limited, measured, remotely applied disturbance or a simulation
result as the alternatives. The decision is with the owner. Whether the position and current-based position
modes run this motion on the arm once more is the owner's decision; the
follower of this branch has not run on the arm.

### The baseline sitting: the taught motion under the servos' 100 Hz modes (2026-12-10)

The owner asked for one fresh run of the taught motion under 100 Hz
current-based position mode. The sitting ran `x7_follow` of the build
of `96b3f96` on the same file as sittings 19 and 20 (5 Hz low-pass,
shape-preserving cubic): position mode first (F1), then current-based
position mode with the provisional tuning of 2026-08-27
(`config/follow_cbp_75pct_d_id5_p900_params.toml`, every joint limited
to 2.5 Nm) (F2). The reviewer read the sheet through its fourth
version (the fault paths and the handoff below are his); the later
changes (the home tolerance, the paste blocks) were the owner's
decisions and were not read.

**The home move under the example's tolerance.** With `[home]
tolerance_rad = 0.01` one of five position-mode starts completed; four
ended in `home_not_converged` at 0.0123 or 0.0153 rad, with no fault on
the bus. In position mode the elbow sags 0.03 to 0.08 rad under the
forearm's weight after the home move, and the follower's correction
raises its command in steps. The elbow sticks 0.012 to 0.03 rad short
of the goal while the offset rises, breaks away at an offset of about
0.09 rad, lands 0.0153 rad past the goal (10 encoder counts) and stays
there while the offset is lowered; the retries run out. The tolerance
lies inside the elbow's friction band, as the learning study found in
November. The owner set 0.03 rad for the sitting
(`config/follow_near1k_baseline.toml`: the example with that one value
changed). Under it three position-mode runs and the current-based run
all completed, each home move converging at its second measurement
(0.012 to 0.015 rad left in position mode, 0.0015 rad in current-based
position mode).

**Tracking.** Largest and rms error over the motion's 14.04 s, each
run against its own reference [deg]:

| Joint | 100 Hz position mode | 100 Hz current-based position mode | 1 kHz PD with the levels (B4) |
|---|---|---|---|
| Shoulder pan | 1.95 / 0.71 | 0.64 / 0.19 | 0.47 / 0.15 |
| Shoulder tilt | 2.80 / 1.16 | 5.99 / 2.69 | 2.91 / 1.04 |
| Upper-arm twist | 1.48 / 0.42 | 1.11 / 0.24 | 0.61 / 0.19 |
| Elbow | 5.72 / 2.78 | 4.41 / 2.34 | 3.64 / 1.42 |
| Forearm twist | 1.20 / 0.30 | 0.42 / 0.10 | 0.73 / 0.18 |
| Wrist flex | 2.57 / 0.74 | 0.79 / 0.33 | 1.18 / 0.42 |
| Wrist rotation | 0.33 / 0.08 | 0.23 / 0.07 | 0.22 / 0.05 |

- **Position mode repeats.** The four completed runs of the evening
  agree within 0.1 degree of rms on every joint, and with the run of
  2026-09-01 (the table above); the common delay is 60 ms again.
- **Current-based position mode follows with about 15 ms of delay**
  (the one delay for all seven joints that leaves the least error), so
  its five lighter joints track two to four times closer than in
  position mode.
- **Its tilt is the worst of the three,** 2.69 degrees of rms and 6.0
  at the most, as on the four other motions this tuning ran on.
- **Beside the 1 kHz PD:** current-based position mode is behind on the
  tilt (2.6 times the rms) and the elbow (1.6 times), ahead on the
  forearm twist and the wrist flex, and level on the pan, the twist
  and the wrist rotation. One run of each mode on one motion: a few
  hundredths of a degree decide nothing, and as before the comparison
  does not isolate the loop rate.

**Deadline misses in the follower's log.** Every home measurement costs
one controller deadline (the follower reads the arm's state without
sending a command; the log shows one 20 ms row spacing there and none
elsewhere): six in an aborted run, two in each run under 0.03 rad,
none inside a motion.

**The handoff.** The follower leaves the servos in its operating mode
(3 or 5), which a power cycle does not undo. After the last run the
torque switch was read as 0 on all eight servos, operating mode 0 was
written back and read back, and five registers of each servo
(operating mode, torque switch, the three position gains) read as they
had before the first run, twice. The sheet places a power cycle
between those two readouts; the owner did not cycle the power there
(his account, given after sitting 21), so the second readout, whose
file is named `servo-state-after-power.txt`, repeats the first on
servos that had stayed powered. What the handoff shows is therefore
the operating mode restored and those five registers equal; it does
not show a servo's other volatile registers back at their power-on
values. Sitting 21 ran on that state. The servos were switched off
after it.

**State.** The four baselines the owner asked for are in: position
mode (recorded and fresh), current-based position mode (fresh), the
host-side computed torque (recorded, no tracking baseline) and the
loop-rate simulation. The sitting is over and archived
(`near1k-baseline-20261210/` in the manifest). The pushed runs
followed the same evening (next section).

### Sitting 21: the arm pushed by hand, in a hold and in the motion (2026-12-10)

The owner wanted to feel how the arm reacts to a push while it moves,
not to measure it. The sheet's fourth version therefore says nothing
about how to push: it gives what the simulations showed and what ends
a run. The reviewer's recommendation to hold both manual runs stood
(the speed stop does not bound the contact force) and he did not read
that version; running was the owner's decision. The servos had not
been power cycled since the baseline sitting's follower runs (see its
handoff); the two unpushed tracks below repeat sitting 20's figures.
Build of `96b3f96`,
sitting 20's gains and friction levels, reply-paced loop, SCHED_FIFO
80 on CPU 3, after a clean torque-off probe (60,003 cycles, largest
period 1.203 ms). No read or write failed in any launch.

| Launch | What the log shows | End |
|---|---|---|
| `c1-hold` | The hold from the upright release, pushed three times in 14 s: the elbow up to 14.7 degrees off (1.26 rad/s), the tilt 6.2, the pan and the twist 6. The elbow's feedback at its 1 Nm cap in 1287 updates | The operator's ENTER, no stop |
| `c2-track` | The track refused at the release: the home move from where the arm stood and the motion did not fit the 40 s window. The arm held | ENTER |
| `c2-track-2`, `c2-track-2-2` | The taught motion, not pushed, at 1000.05 and 1000.04 Hz (largest interval 1.21 ms) | `DONE` twice |
| `c2-track-3` | The elbow pushed 40 degrees off 3.4 s into the motion, its feedback at the cap; let go, it came back at 2.02 rad/s | The 2 rad/s speed stop |
| `c2-track-4` | A first push survived (elbow 6.0 degrees off, tilt 5.4). Then the pan held back for 0.8 s, 15 degrees behind its reference; let go, it came back at 2.02 rad/s | The 2 rad/s speed stop |
| `c2-track-stop-6` | Speed stop at 6 rad/s. Two pushes survived: the elbow 9.3 degrees off and the tilt 7.1; then the elbow 21.6 degrees off, back at 2.02 rad/s and within 2 degrees after 0.22 s. A third carried the elbow 33.7 degrees past its reference | TRACK LOST (20 degrees for 0.5 s) |
| `c2-track-stop-6-2` | The first push carried the elbow 28.4 degrees behind its reference | TRACK LOST |

- **The sheet ended the sitting on any update at a cap in the hold.**
  The owner went on to the track after `c1-hold`: his decision at the
  arm.
- **The two runs without a push repeat sitting 20's.** Largest error
  and rms over the motion [deg]: pan 0.50 and 0.16, then 0.49 and
  0.17; tilt 4.26 and 1.10, 2.92 and 1.05; twist 0.70 and 0.21, 0.61
  and 0.21; elbow 3.97 and 1.53, 3.55 and 1.49; forearm twist 0.71 and
  0.18, 0.70 and 0.18; wrist flex 1.12 and 0.43, 1.15 and 0.37; wrist
  rotation 0.20 and 0.05, 0.21 and 0.06. With B4 and its repeat that
  makes four runs of these settings: the rms within 0.1 degree on
  every joint but the elbow (1.37 to 1.53), the tilt's largest error
  between 2.9 and 4.3 degrees.
- **Tracking resumed after some observed deviations.** With a joint up
  to 9 degrees off, and once 21.6 degrees for less than half a second,
  the track went on, and no deviation was followed by ringing in the
  log. (Reworded on 2026-12-12 after the reviewer's reading. This item
  said "a light push is absorbed" and gave a return "within 2.2 s". The
  force of a push and the moment of its release were not measured, so
  the logs establish neither how light a push was nor a recovery time
  from the release.)
- **The elbow gives way first.** Its feedback reaches the 1 Nm cap at
  about 6 degrees of error; past that a push meets a constant torque,
  and a firm one carries the joint 20 to 40 degrees.
- **A joint let go at its cap comes back at about 2 rad/s** (the elbow
  from 21.6 and 40 degrees, the pan from 15). That is the value the
  sheet had set the speed stop to, so the stop answered the return,
  not the push. The simulations had shown the same: from 3 N on, the
  return trips the 2 rad/s stop.
- **The speed stop's upper bound became 6 rad/s** on the owner's word
  after the first two pushed runs (`--speed-stop` accepted 4 at most;
  the default stays 4; `82e2aeb`, a separate build). The reviewer has
  not read that change. Under it the speed stop no longer fired, and
  the loss watch ended both runs instead: the track is dropped and the
  arm holds, powered, where it is.
- **The owner's account.** Of the runs ended by the speed stop: "I
  couldn't judge anything." He gave no judgement of the two runs at 6
  rad/s. He first asked for every stop to be removed, then for the
  reasons instead, and closed the sitting when taking out the loss and
  stall watches turned out to need a code change with its simulation
  (about an hour).

**State.** The pushed runs are done and archived
(`near1k-s21-20261210/` in the manifest). What the logs show is in the
list above; how the push feels in the hand over a whole motion stays
unjudged, because every firmly pushed track ended early by a stop or a
watch.

### Where the study stands at its close (2026-12-10)

The owner closed the study with sitting 21. What it reached, each item
with the section that carries its figures:

- **The arm follows a taught motion under 1 kHz current-mode
  control.** All seven arm joints run a plain PD with the model's
  gravity and feedforward terms on the reply-paced loop (`x7_pd
  --joint all --level A --track`), at 1000.04 Hz in sitting 21's two
  completed tracks, their largest interval 1.21 ms.
- **Tracking of the taught motion** (14.04 s, four runs of the final
  settings in sittings 20 and 21): largest error 0.2 to 1.2 degrees on
  the pan, the twist, the forearm twist and the two wrist joints, 2.9
  to 4.3 on the tilt and 3.5 to 4.0 on the elbow.
- **Against the servos' own 100 Hz modes** (the baseline sitting): the
  1 kHz PD has a smaller rms error than position mode on every joint.
  Against current-based position mode it is ahead on the tilt and the
  elbow, behind on the forearm twist and the wrist flex, and level on
  the other three.
- **Pushed by hand** (sitting 21): tracking resumed after some observed
  deviations, with no ringing in the log; larger ones ended the run, by
  the speed stop at 2 rad/s and by the elbow's loss watch (`TRACK LOST`)
  in both runs at 6 rad/s. The force and the release times were not
  measured. How it feels over a whole motion is not judged.

The settings of the last qualified runs (sitting 20's B4), from the
repository root with the motion file's path for `MOTION` and a new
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

Left as they are:

- **The remainders on the arm:** the elbow sticks and is up to 4.0
  degrees off, the tilt keeps a one-sided error while it lifts, and
  the forearm twist rings briefly. The owner holds that no further
  friction level would act on them.
- **One failed read** in sitting 20, at rest after a motion, cause
  unknown; none in sitting 21's launches.
- **The loss and stall watches are fixed in the code.** A run that is
  meant to be pushed firmly through a whole motion needs them
  switchable; that was not built.
- **The reviewer has not read** the baseline sheet's last three
  versions, the push sheet's fourth, or the speed stop's bound of 6
  rad/s (`82e2aeb`).
- **Hardware sessions** keep following [bring-up](../hardware/bringup.md); every
  powered start stays the owner's decision.


### Sitting 22: the taught motion again on the build of `main` (2026-12-16)

**Result:** on the merged library the arm repeated the demonstration.
Both tracks of sitting 20's B4 command completed, at 1000.03 and
1000.06 Hz, with no failed read and no update at any bound, and their
errors lie within the spread of the four earlier tracks with these
settings. The between-run check paused both for the forearm twist's
known ring.

**Why the sitting.** The owner wanted the demonstrated tracking run
again with the updated library. Since the last powered build
(`82e2aeb`, sitting 21) the near-1 kHz and learning branches were
merged and `x7_pd` took its loop preset, PD setup and track pre-checks
from the library (`0782d1a`); its own start sequence and `x7_pd.cpp`
did not change. The sitting ran a build of `fcc2a9c` (version 0.2.0).
Before the sheet: the full suite with the slow tests passed on that
build (1121 of 1121) with the build's own mi-lib libraries, and the
paste blocks ran on the emulator; their console text was sitting 21's
line for line, apart from the hold's window and the emulator's timing.
The owner confirmed the sheet (a hold, then the track twice); no
reviewer reading was asked for (the owner: the reviewer is gone).

| Run | Outcome | The check |
|---|---|---|
| Probe | 1000.009 Hz, one overrun (largest period 1.521 ms), no failure | |
| D1 hold, first launch | Void: no ENTER within 8 s of `READY` (the owner was reading the console); the arm floated and the timeout's verified shutdown followed | |
| D1 hold | Every joint within 0.18 degree of its release, fastest 0.06 rad/s | Allowed |
| D2 taught motion | `DONE`; 1000.03 Hz, largest interval 1.523 ms | Pause: `rings`, the forearm twist, 12 reversals in one second |
| D2 again | `DONE`; 1000.06 Hz, largest interval 1.150 ms | Pause: `rings`, the forearm twist, 16 reversals in one second |

The second D2 started 12 s after the first ended, on the owner's
decision at the arm, before the check had read the first; its pause
was one the sheet lets the owner go on from. Neither run showed
anything unusual to the owner.

**The taught motion beside the earlier tracks of these settings,**
largest error and rms over the motion's 14.44 s with its rests
[deg] (`pd_track.py` on every log; up to 0.03 degree from the closing
table's figures, which leave the rests out):

| Joint | B4 | B4 again | Sitting 21, first | Sitting 21, second | D2 | D2 again |
|---|---|---|---|---|---|---|
| Shoulder pan | 0.47 / 0.15 | 0.43 / 0.15 | 0.50 / 0.16 | 0.49 / 0.16 | 0.53 / 0.16 | 0.50 / 0.16 |
| Shoulder tilt | 2.91 / 1.05 | 3.44 / 1.14 | 4.26 / 1.10 | 2.92 / 1.06 | 3.92 / 1.20 | 2.89 / 1.05 |
| Upper-arm twist | 0.61 / 0.19 | 0.67 / 0.21 | 0.70 / 0.21 | 0.61 / 0.21 | 0.83 / 0.22 | 0.65 / 0.20 |
| Elbow | 3.64 / 1.43 | 3.49 / 1.38 | 3.97 / 1.57 | 3.55 / 1.52 | 4.24 / 1.68 | 3.38 / 1.45 |
| Forearm twist | 0.73 / 0.17 | 0.66 / 0.17 | 0.71 / 0.18 | 0.70 / 0.18 | 0.67 / 0.17 | 0.67 / 0.18 |
| Wrist flex | 1.18 / 0.42 | 1.06 / 0.47 | 1.12 / 0.43 | 1.15 / 0.37 | 1.04 / 0.35 | 1.09 / 0.37 |
| Wrist rotation | 0.22 / 0.05 | 0.26 / 0.06 | 0.20 / 0.05 | 0.26 / 0.06 | 0.26 / 0.06 | 0.20 / 0.05 |

- **The second D2 lies within the earlier spread on every joint.** The
  first has the largest elbow error of the six (4.24 degrees, rms
  1.68) and a tilt rms 0.06 degree above the earlier range; its elbow
  began the motion 4.22 degrees short (2.11 to 3.34 before, 2.29 in
  the second D2). Sitting 20 already showed this run-to-run spread
  with unchanged settings.
- **The elbow's error in the home move was larger** (6.01 and 5.54
  degrees against 3.41 to 4.58), with the elbow standing 3.9 s in each
  move. The release left it 58 and 32 degrees from the motion's first
  posture, against 5 to 22 in the earlier runs, so its slow stick and
  slip went on over a longer move.
- **The forearm twist's ring** came 5.6 to 5.8 s into the motion, where
  it came in sittings 19 and 20 (8 to 16 reversals there).

**The pan's flicker.** The owner saw the pan flicker without pause in
the home move and the motion, and stop at rest. The logs show a
component with that pattern, the same in the earlier build's runs:

| Band | Applied torque, moving [mNm rms] | At rest | Its D part, moving | Error, moving [counts rms] |
|---|---|---|---|---|
| 2 to 10 Hz | 21.6 | 1.5 | 10.5 | 0.70 |
| 10 to 40 Hz | 21.5 | 3.0 | 18.0 | 0.29 |
| 40 to 150 Hz | 27.9 | 5.4 | 26.0 | 0.18 |
| 150 to 500 Hz | 31.6 | 8.9 | 29.1 | 0.26 |

(The second D2; B4 again gives 20.9, 21.3, 28.1 and 31.7 mNm moving.)

- **Above 10 Hz most of the pan's torque ripple is the damping term**
  (Kd times the velocity error). While the pan moves its reading steps
  by a count about 200 times a second and the velocity estimate steps
  with it; at rest the estimate's hysteresis holds it, and the ripple
  stops.
- **At the encoder it is small:** 0.2 to 0.3 counts above 10 Hz, about
  0.02 degree. Whether the torque shakes the arm visibly beyond the
  encoder the log cannot show; nothing else in it matches the
  owner's account as well.
- **The pan's worst second** of the 4 to 40 Hz error comes 10 to 11 s
  into the motion in every run, where its reference turns back and
  forth near -15 degrees: about 6 reversals in that second over 8
  counts, under the flag. It is the tremor the owner saw in sitting
  20's B3.
- **The lever,** if the flicker is to go, is the velocity estimate
  (more filtering while moving, for example). Nothing is planned.

**State.** Sitting 22 is over and archived (`near1k-s22-20261216/` in
the manifest, 7 files). The demonstration's settings stay those of
the closing section; the program that runs them is now the library's
build.
