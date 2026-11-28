# Near-1 kHz current-mode control

This page describes the reply-paced 1 kHz loop: why it exists, how it is
paced, the limits agreed for it, and what has been measured so far. It
replaces the strict qualification route of
[control-rate qualification](control-rate.md) for the 1 kHz goal; that page
remains the record of the earlier investigation. The 100 Hz loops and their
limits are unchanged.

**Status (2026-11-28).** The pacing is measured on the arm with torque off
and meets every limit below at 4 Mbps. The loop exists in the library, is
wired into `x7_float --loop reply`, and passes its simulation and emulator
tests. It has not yet driven the arm with torque on: that first sitting
follows the external review.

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
| Feedback interval above 10 ms | the run stops and the arm is released |
| Three failed reads in a row, or 10 ms without fresh feedback | the run stops and the arm is released |
| A command computed from feedback older than 10 ms | refused; the run stops and the arm is released |
| A failed write | the run stops and the arm is released |

"Released" is the verified shutdown every powered app uses: zero goal
current, torque off, and bus silence (so the servo watchdogs act) if that
does not complete. As with any stop of a current-mode session, the arm then
falls limp.

A failed read is retried without a write in between, so the servos keep
their last goal current meanwhile. In `x7_float --loop reply` a reply later
than 3 ms counts as a failed read and the bus then stays quiet for 2 ms
(one adapter tick plus a full reply) before the retry. One lost or corrupted
reply therefore costs an interval of about 6 ms and the run carries on; a
second failure in a row passes the 10 ms rule and stops it. The host deadman
(250 ms) and the servo Bus Watchdog (100 ms) stay armed and unchanged behind
these rules.

`tools/rate_limits.py` computes the first table from a probe log or from a
reply-paced `x7_float` log, and prints PASS or FAIL per limit.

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
([manifest](../records/data-archive.md)).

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
  continues. The emulator answers on its own polling tick of about 1.05 ms,
  so it shows about 950 Hz and cannot meet the rate limit; that is a
  property of the emulator.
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
(see [usage](../guide/usage.md)). What differs in reply mode:

- the control thread takes the real-time policy before any bus contact, and
  a refused policy stops the app there;
- the operator instructions are printed before the switch to current mode,
  because nothing retransmits the preload afterwards and the first cycle
  must follow the switch at once;
- the once-per-second console report is dropped, and a loop summary (rate,
  intervals, failures, reply-to-write times) is printed after the run;
- the log carries `# loop: reply`, the loop's parameters, and a footer with
  its counters. `check_float_log.py --reply` validates it; every other mode
  of the checker refuses it, since the float acceptance was defined at
  100 Hz.

Gravity compensation is the first powered test because its command depends
only on the measured posture: no feedback gain depends on the loop rate, so
the run exercises the loop itself (timing, limiter, writes, stop rules)
with a control law already accepted on the arm.
