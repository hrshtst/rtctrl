# Learning trials on hardware

!!! warning "Status: H0 and H1 run on 2026-11-12; H2 run on 2026-12-11"
    **Stages H0** (repeated zero-offset runs) **and H1** (the ILC series)
    **were run on the arm on 2026-11-12**, in a second series after the first
    series had ended in H0; what happened is in [results](#results). **H2**
    (feedback-error learning) **was run on the arm on 2026-12-11**, in a
    third series with a home tolerance of 0.03 rad; after the sitting the
    owner set its stop rules aside, and the series is closed
    ([H2 of the third series](#h2-of-the-third-series)). The transfer check
    has not been run.
    The procedure rests on the method's
    [simulation acceptance](../theory/learning-control.md#simulation-acceptance),
    which is necessary and never sufficient: a simulation pass does not show
    how the arm will respond.

The [bring-up checklist](bringup.md) governs every powered step on this page,
its [safety section](bringup.md#safety-read-first) above all. This page does
not repeat that text, and nothing here relaxes it. The commands are those of
[learning between follow trials](../guide/usage.md#learning-between-follow-trials)
and [learnability analysis of follow logs](../guide/usage.md#learnability-analysis-of-follow-logs);
the method is described in the
[position-based learning control](../theory/learning-control.md) note.

## Purpose and scope

The demonstration: tracking of one taught reference improves by repetition
with iterative learning control (ILC) acting through the position command, in
plain position mode at 100 Hz, on the servo-side follower `x7_follow`.
Afterwards, as stage H2, which the owner wants and which comes after H1:
feedback-error learning (FEL) on the same reference and the transfer of its
weights to a second taught reference.

Out of scope:

- any adaptation inside a run: every offset is computed offline between runs
  and stays fixed during one (the proper form of the
  [Slotine and Li law](../theory/learning-control.md#slotine-and-li-adaptive-control-in-position-form)
  stays in simulation);
- current mode and current-based position mode;
- control rates other than 100 Hz;
- lifting or widening any existing limit, gate, tolerance or timeout (the
  offset limits can only be lowered, and are not lowered here; the tracking
  gates of the first series are tightened below the follower's existing
  values, and a later series returning to those values is not a widening).
  One departure is recorded (noted 2026-11-19): the second series' home
  tolerance, 0.02 rad against the 0.01 rad of the baseline run and the first
  series, is a widening. It was set at the owner's request after the first
  series' finding, for a new series declared before its first run
  ([the first series and the home tolerance](#the-first-series-and-the-home-tolerance)).
  A second departure is recorded on 2026-11-19: the third series' home
  tolerance, 0.03 rad against the second series' 0.02 rad, is a further
  widening. It was made at the owner's request on the reviewer's
  recommendation, for a new series declared before its first run
  ([the home sequence and the third series' tolerance](#the-home-sequence-and-the-third-series-tolerance)).

## What changes on the arm

Compared with a plain `x7_follow` run of the same reference (details in
[the follower with an offset](../guide/usage.md#the-follower-with-an-offset)):

- **The command** at tracking sample `i` is `q_d(t_i) + delta[i]`: the
  reference plus a learned offset bounded by 0.15 rad on every joint and
  sample, whose change is bounded by 0.5 rad/s. The follower only reads and
  checks the offset file, before the bus is opened (`--check` included): its
  grid and [reference signature](../guide/usage.md#the-reference-signature)
  must be this run's, every value and rate must be within the limits, and
  every command must lie inside the model's joint limits. It then prints
  `command offset accepted: method METHOD, trial K, max |delta| X rad, sha256 HASH`.
- **A new phase, `offset_ramp`,** runs after homing: the command moves from
  the last homing command (the home goal, home correction included) to
  `q_d(0) + delta[0]` at no more than 0.5 rad/s per joint, then holds there
  for `home.settle_time_s`. As in homing, no tracking gate is evaluated in it.
- **With a zero offset** (every H0 run, and trial 0 of every series) the ramp
  removes the home correction before tracking starts. The arm therefore
  settles to its uncorrected rest during the ramp, instead of dropping there
  in the first tracking cycles as the plain follower does. Expect a sag of the
  size the plain run showed: in the archived plain run of the taught
  reference, the mean tracking error of the elbow (canonical joint 3) was
  39.8 mrad below the reference (theory note
  [evidence](../theory/learning-control.md#evidence)).
- **The final hold** commands `q_d(T) + delta[N-1]`: the last offset sample
  stays applied until the operator supports the arm and presses Enter. Abort
  holds are unchanged: they hold the measured posture and carry no offset.
- **The tracking-error safety gates work as in the plain run** and are judged
  on the reference `q_d`, never on the command; their values for the first
  series are tightened (see [settings](#settings)). As in the plain run, they are
  evaluated only during tracking: homing has its own strict tolerance, and
  neither the `offset_ramp` nor the final hold evaluates a tracking gate. A
  gate trip ends the run in an abort hold at the measured posture, which
  also waits for the operator's Enter. The log keeps its schema:
  `qrefN_rad` is the reference, `qcmdN_rad` the command sent, and
  `errorN_rad` stays `q - qref`.

Everything else is the plain follower: homing, the feedback-synchronized
cycle, the servo Bus Watchdog and the host deadman, stale-command rejection,
the operator's final Enter and the verified shutdown. Posture runs
(`--hold-current`, `--sweep-current`) take no offset; the combination is
refused before the bus is opened.

Within a run, nothing in the software stops an offset that is wrong but inside
its bounds, apart from the tracking gates. The follower's existing values
(those of the baseline bundle) warn at 0.2 rad and abort at 0.5 rad sustained
or 1.0 rad, far above the errors expected here; for the first series the
owner has adopted tighter ones (warning at 0.15 rad, abort at 0.2 rad
sustained for 0.2 s or 0.3 rad at once; see [settings](#settings)). The
bounds limit what such an offset can do: the command departs from the
validated reference by at most 0.15 rad per joint, and that departure changes
by at most 0.5 rad/s. During a run the operator and the power cutoff are the
protection; between runs, the stop rules below.

## Preconditions

All of these hold before the first sitting. The trials do not start
otherwise.

1. **The bring-up safety conditions hold** for every powered run: the
   actuator power cutoff within reach (the cutoff is the stop; `deactivate()`
   is not an emergency stop), the operator at the robot for every powered
   run, the workspace under the arm clear, and the arm supported from below
   whenever torque goes off, which happens at the end of every run. The
   support arrangement during the runs is the owner's responsibility and has
   been settled by the owner.

2. **The software** is the reviewed commit, built, with its full test suite
   green on that build (`ctest --test-dir build --output-on-failure`, labels
   `unit` and `integration`), and the commit hash recorded in the series
   notes. Every bundle's `manifest.toml` records `git_commit` and
   `git_dirty`; they must be that hash and `false`.

3. **The emulator rehearsal of the hardware frontend with an offset passes
   on the reviewed commit.** The ctest `x7_follow_offset_emulator_smoke`
   (`tests/integration/follow_offset_emulator_smoke.sh`, label
   `integration`) runs `x7_follow` over the bus emulator: a run with the zero
   offset, an `ilc` update on that run's hardware-frontend log, a run with
   the resulting nonzero offset through `offset_ramp`, tracking and the final
   hold, and an over-limit offset refused before the bus is opened. The trials
   do not start without it. It does **not** show how the arm responds: the
   emulated servo has no dynamics (no gravity, no friction) and moves straight
   to each goal, so it rehearses the plumbing and the lineage, not the arm.
   It also ends its hold by `wait_time_s`, so the operator's Enter-ended hold
   that the series uses is not covered by any automated test; that hold is
   unchanged from the plain follower, which has ended every earlier hardware
   follow run that way. In addition,
   rehearse this page's H0 command lines once against `dxl_emu`
   (`./build/apps/dxl_emu --link /tmp/ttyDXL &`, then `--port /tmp/ttyDXL` on
   every `x7_follow` run) in a rehearsal directory of its own. Without
   `--port`, `x7_follow` opens the port of the hardware configuration, which
   is the real arm's.

4. **A working directory for the series**, new, outside the repository, with
   a unique file name for every trial. Run every command from the repository
   root of the reviewed build; all paths are under `$series`:

    ```sh
    run_stamp=$(date +%Y%m%d-%H%M%S)
    series="/path/outside/the/repository/learning-ilc-${run_stamp}"
    mkdir "$series"   # refuses an existing directory
    ```

    The parent directory is the one the owner chooses for the series data,
    outside the repository; it is not named here.

    ```text
    learning-ilc-STAMP/
      follow.toml  learn.toml  reference.zvs
      sim/                          the simulated series
      params_P_*.toml               servo parameter dumps of opening P
      offset_0.csv ... offset_5.csv
      report_1.toml ... report_5.toml
      zero_1/  zero_2/              H0 runs 1 and 2 (bundles)
      trial_0/ ... trial_5/         trial_0 is H0 run 3 (bundles)
      h0_repeat.json  anatomy_*.json
      notes.txt                     sitting notes
    ```

    The third series, which runs [H2](#stage-h2-feedback-error-learning-and-the-transfer-check),
    is named `learning-fel-${run_stamp}` (as prepared,
    `learning-fel-20261119-220423`, in the same parent directory as the other
    two) and has a flat layout, without a `fel/` level:

    ```text
    learning-fel-STAMP/
      follow.toml  learn-fel.toml  reference.zvs
      sim/                          the simulated series (five FEL updates)
      params_P_*.toml               servo parameter dumps of opening P
      offset_0.csv ... offset_5.csv
      weights_0.toml ... weights_5.toml
      report_1.toml ... report_5.toml
      zero_1/  zero_2/              optional repeatability runs (bundles)
      trial_0/ ... trial_5/         bundles
      h0_repeat.json  anatomy_*.json
      notes.txt                     sitting notes
    ```

5. **The reference and the follow configuration are fixed for the whole
   series.** The reference is the taught trajectory chosen for the
   demonstration (theory note [evidence](../theory/learning-control.md#evidence)),
   copied into the series directory; its SHA-256 equals that of the reference
   in its archived position-mode baseline bundle. `follow.toml` is a copy of
   `config/follow_example.toml` with:

    - `model` and `hardware_config` pointing at the reviewed checkout's
      `models/crane_x7/crane_x7.ztk` and `config/crane_x7.toml` (input paths
      are relative to the TOML file that names them), `reference =
      "reference.zvs"`, and `motor_parameters` as in the baseline bundle;

    - `[control] rate_hz = 100.0` and `mode = "position"`;

    - `[reference_processing]`, all five keys, as in the baseline bundle's
      `follow.toml`, and `[home]` and `[finalization]` likewise
      (`[finalization] wait_time_s = 0`: the hold ends at the operator's
      Enter). These stay unchanged within the series: the reference signature
      covers `[reference_processing]`, and the update filters the error over
      the tracking and final-hold rows together;

    - for the first series, `[safety]` with the tightened gates the owner
      adopted (see [settings](#settings)) in place of the baseline bundle's:

        ```toml
        [safety]
        warning_error_rad = 0.15
        sustained_abort_error_rad = 0.2
        sustained_abort_time_s = 0.2
        immediate_abort_error_rad = 0.3
        ```

        These keys are not part of the reference signature, so they do not
        bind the offsets; being in this file, they are the same in the
        simulated series;

    - the servo keys of `config/follow_sim_servo_like.toml` in `[simulation]`,
      so that the same file drives the simulated series (`x7_follow` ignores
      `[simulation]`);

    - `[learning]` without `offset` (every run names its offset with
      `--offset`) and with both limits at their defaults.

    *As run (noted 2026-11-19):* the first series took `[home]` from the
    baseline bundle, with `tolerance_rad = 0.01`; the second series declared
    `[home] tolerance_rad = 0.02` before its first run and kept every other
    key, the tightened `[safety]` included
    ([the first series and the home tolerance](#the-first-series-and-the-home-tolerance)).
    The third series (H2) declares `[home] tolerance_rad = 0.03` before its
    first run and keeps every other key of the second series' file
    ([the home sequence and the third series' tolerance](#the-home-sequence-and-the-third-series-tolerance)).

6. **The learn configuration** `learn.toml` is a copy of
   `config/follow_learn_example.toml` with `[ilc] phi = 0.5`; every other key
   keeps the default, which is the value in the [settings](#settings) table.

7. **The servo parameters are dumped** before the follower runs and again
   after them (see [opening steps](#opening-steps-at-power-on-and-after-any-issue)).
   The offset is not
   bound to the servo gains: nothing checks that the servos are the ones the
   offset was learned with, and the dumps are how a change is detected.

8. **The same series has first been run in the servo-like simulation**, with
   the same reference, follow and learn configuration and number of trials,
   and its outputs kept (the testing ladder). It must complete all five
   updates without a refusal, meet the [H1](#stage-h1-the-ilc-series) stop
   rules S3, S5, S6 and S7, have its aggregate RMS fall at every trial (S4
   with no non-repeatable part: the simulation is deterministic) and meet the
   success criterion; otherwise the hardware series does not start. It is
   run before H0 and checked then against the proposed numbers, and its kept
   outputs are checked again against the numbers fixed after H0, before H1
   starts. A learned offset does not transfer from this simulation to the
   arm: the hardware series starts again from the zero offset.

    ```sh
    sim="$series/sim"
    mkdir "$sim"
    ./build/apps/x7_follow_learn init --follow-config "$series/follow.toml" \
      --output "$sim/offset_0.csv"
    for k in 0 1 2 3 4 5; do
      ./build/apps/x7_follow_sim --config "$series/follow.toml" \
        --offset "$sim/offset_$k.csv" \
        --log "$sim/trial_$k.csv" --motion "$sim/trial_$k.zvs" || break
      if [ "$k" -lt 5 ]; then
        ./build/apps/x7_follow_learn ilc --config "$series/learn.toml" \
          --follow-config "$series/follow.toml" --log "$sim/trial_$k.csv" \
          --offset "$sim/offset_$k.csv" --output "$sim/offset_$((k + 1)).csv" \
          --report "$sim/report_$((k + 1)).toml" || break
      fi
    done
    uv run --project tools tools/follow_learnability.py anatomy \
      --json "$sim/anatomy.json" "$sim"/trial_[0-5].csv
    ```

9. **The archive destination** has been prepared by the owner (see
   [records](#records)).

### Opening steps at power-on and after any issue

The opening steps below follow the [bring-up steps](bringup.md#steps), which
govern them. They are done once when the arm's power is turned on, and again
after any issue (a fault, a stop, a power cut, anything unexpected), before
the next follower run; they are not repeated as a matter of course between
runs or sittings. `P` numbers the openings in file names (1 for the first,
the next number for each repetition).

1. Power on (when the power was off) and connect, with the power cutoff
   within reach.

2. Scan (no torque): `./build/apps/dxl_inspect --port /dev/ttyUSB0 scan`;
   ids 2 to 9 respond.

3. Read streaming (no torque): `./build/apps/x7_read 20`; positions track,
   voltage about 12 V, temperatures sane. Note the temperatures.

4. Dump the parameters (torque off):
   `./build/apps/dxl_inspect --port /dev/ttyUSB0 dump-params "$series/params_P_before.toml"`.

5. First motion, wrist only: `./build/apps/x7_move_simple 6 0.3`; anything
   but `complete` is an issue, and no follower run follows it.

6. After the first `x7_follow` run since this opening, and again after the
   last one before the power goes off or the next opening, dump the
   parameters (torque off, arm at rest) to `params_P_first.toml` and
   `params_P_after.toml`, and note the temperatures from `x7_read 20`.

`params_P_first.toml` and `params_P_after.toml`, the two dumps that bracket
the follower runs, must be identical; a difference stops the series until the
owner has reviewed it. The `before` dump may differ from them in two ways:

- (a) in gain and profile registers, since every activation writes the
  operating mode (on which the servo resets its gains and profiles), then the
  follower's position P gain and any motor-parameter file
  ([backing up and restoring motor parameters](../guide/usage.md#backing-up-and-restoring-motor-parameters));
- (b) in the `operating_mode` field itself, when the last program that used
  the arm before this opening left another mode in the register (for example
  current mode, 0, from work outside this study): the register is
  non-volatile, and every activation writes the configured mode. For
  `x7_move_simple` (the modes of `config/crane_x7.toml`) and `x7_follow`
  (`mode = "position"`) that is position mode, 3, on all eight servos. Part
  (b) was added on 2026-12-11, before the first run of the third series.

Record such a difference; a difference in any other field stops the series.

### Conducting one run

Every `x7_follow` run of a series is conducted the same way. The console
behaviour below is that of the follower's source, as seen in the emulator
rehearsal.

- **Before the bus is opened** the follower prints `command offset accepted:
  method METHOD, trial K, max |delta| X rad, sha256 HASH`: check the method,
  the trial and the hash against the offset meant for this run. It then
  prints `bus: ...` and activates.
- **During homing, the `offset_ramp` and tracking nothing is printed** unless
  a warning is raised (a `warning:` line, for example `warning: tracking error
  X rad on joint J`). A `warning:` line is recorded, and it fails the run
  under G1 and S1.
- **The `offset_ramp`** takes at most (0.15 + 0.15) / 0.5 = 0.6 s with the
  default limits (the home correction and the offset's first sample are each
  at most 0.15 rad per joint), rounded up to whole cycles, plus
  `home.settle_time_s` (0.3 s in the example configuration). With the zero
  offset a slow settle of tens of mrad, mostly at the elbow, is expected; a
  jump, vibration or noise is not (cut power, as the bring-up page says).
- **When tracking ends** the follower prints `tracking complete: support the
  arm from below, then press Enter to disable torque (timeout T s)`. Do not
  touch the arm for the first 2 s of the hold: the update reads up to the
  first 200 hold rows (2 s at 100 Hz) and filters them together with the
  tracking rows. Then support the arm from below and press Enter. An Enter
  typed before the hold begins is discarded (the hold's first check of the
  keyboard drains it). Without an Enter the run ends after
  `operator_timeout_s` (60 s in the example configuration) with status
  `operator_timeout` and a nonzero exit status, and torque then goes off as
  at any end of a run: the arm must be supported before that. An abort hold
  prints `run aborted: support the arm from below, ...` and waits for Enter
  in the same way.
- **At the end** the follower prints `created bundle ...`, the result line
  `follow hardware: STATUS, N controller cycles, home X rad, tracking Y rad`,
  then the `hardware timing:` and `hardware faults:` lines. In the result
  line, `home` is the worst home error and `tracking` the worst error of the
  measured position against the reference `q_d` over the tracking samples,
  not against the command.
- **A nonzero `deadline misses` count in the `hardware timing:` line is
  expected**, and by itself is not a stop. Homing measures the home error
  once after the homing settle and once after each home-correction settle,
  and each measurement is a cycle in which the follower only reads the state
  and submits no command. The hardware layer counts such a cycle as a
  controller deadline miss; in position mode the servo keeps its previous
  goal for it. Where a missed cycle falls is what matters, and `anatomy`
  shows it (the [missed-cycle check](#the-missed-cycle-check) below).

### The missed-cycle check

A cycle without a submission has no row in the follow log, so it shows as a
step of 2 in `feedback_seq` between consecutive rows. Run on a run's log,
`tools/follow_learnability.py anatomy` prints one line per log that counts
these gaps and attributes each to the phase of the row before it:

```text
missed cycles (feedback_seq gaps): home A, home_correction B, offset_ramp C, tracking D, finalizing E (first 200 rows: F), abort_hold G; total T
```

and writes the same counts to its JSON as the `missed_cycles` object. The
settle rows that precede each home-error measurement are `home_correction`
rows, so the homing misses are expected under `home_correction`. The check,
used by G1 in H0 and by S2 in H1:

- no missed cycle during `offset_ramp`, `tracking`, or the first 200 rows of
  the final hold (C, D and F are 0);
- missed cycles during homing are expected, one per home-error measurement
  (one after the homing settle and one after each home-correction settle),
  and are recorded;
- every `deadline misses` the console reports is accounted for: the console
  count equals the log's total T.

### Home failures

The rule in force, declared on 2026-11-12 for the second series before its
first run (the first series ran without it; see
[the first series and the home tolerance](#the-first-series-and-the-home-tolerance)),
and declared unchanged on 2026-11-19 for the third series before its first
run: a run that ends `home_not_converged` is a void attempt. It stops before
tracking and carries no evidence about learning. It is recorded, and the
trial may be attempted again, at most three attempts per trial; a third home
failure in one trial stops the series. A void attempt is therefore not a
failed run under G1 or S1. H0, H1 and H2 refer to this rule; it is stated
only here.

As decided on 2026-11-19, the rule is unchanged and stays in force for the
third series. What the owner had found too strict was the second series'
home tolerance of 0.02 rad, not this rule, and the reviewer's earlier
proposal of a relaxed rule is withdrawn. The third series is declared with
`[home] tolerance_rad = 0.03` instead
([the home sequence and the third series' tolerance](#the-home-sequence-and-the-third-series-tolerance)).

## Settings

The ILC candidate from the simulation acceptance. None of these changes
during a sitting or a series: a different setting is a different series,
proposed and simulated first (for H2, such a series may start in the same
sitting: [a triggered S4, S5 or S6 in H2](#a-triggered-s4-s5-or-s6-in-h2)).

| Setting | Value | Source |
|---|---|---|
| `ilc.phi` | `0.5` | gain of the [simulation acceptance](../theory/learning-control.md#simulation-acceptance) candidate |
| `ilc.psi_s` | `0.0` | simulation acceptance |
| `ilc.advance_s` | `0.05` s | the measured servo lag, 39 to 77 ms on joints 0 to 5 (theory note [evidence](../theory/learning-control.md#evidence)) |
| `ilc.cutoff_hz` | `2.0` Hz | cut-off of the simulation acceptance candidate |
| `ilc.max_trial_step_rad` | `0.05` rad | simulation acceptance |
| `limits.max_offset_rad` and `[learning] max_offset_rad` | `0.15` rad | the follower's ceiling (also the home-correction clamp) |
| `limits.max_offset_rate_rad_s` and `[learning] max_offset_rate_rad_s` | `0.5` rad/s | the follower's ceiling; the `offset_ramp` moves at it |
| updates | five (trials 0 to 5) | simulation acceptance |
| `control.rate_hz`, `control.mode` | `100.0`, `position` | the only validated hardware rate; the mode of the study |
| `[reference_processing]`, `[finalization]` | as in the archived baseline run | precondition 5 |
| `[home] tolerance_rad` | first series: `0.01` rad, as in the archived baseline run; second series: `0.02` rad; third series (H2): `0.03` rad (`strict = true` and `correction_retries = 5` in all three) | precondition 5; the second series' value was declared on 2026-11-12 before its first run, after the first series' finding ([the first series and the home tolerance](#the-first-series-and-the-home-tolerance)); the third series' value was declared on 2026-11-19 before its first run, at the owner's request on the reviewer's recommendation, after the offline analysis of the recorded home sequences ([the home sequence and the third series' tolerance](#the-home-sequence-and-the-third-series-tolerance)); both are widenings |
| `[safety]` of the first, second and third series | `warning_error_rad = 0.15`, `sustained_abort_error_rad = 0.2` with `sustained_abort_time_s = 0.2`, `immediate_abort_error_rad = 0.3` | adopted by the owner for the first series (2026-11-12), against a worst tracking error of 0.104 rad in the archived plain run of this reference; kept unchanged for the second and third series |

The learn configuration's `[limits]` and the follow configuration's
`[learning]` limits are independent; keep them equal, as here, or the tool can
write an offset that the follower then refuses.

The tightened gates apply to the whole first series, H0 included (H0's third
run is trial 0), and, as declared, to the whole second and third series. The owner
doubts that the arm can track this tightly and adopted them to try first. A gate trip ends the run in its abort hold at the
measured posture, and the series stops there (G1 in H0, S1 in H1). If a run
trips a gate without a fault, that is, the arm simply cannot hold these gates
on this reference, the next series may be declared with the baseline
bundle's own gates (`warning_error_rad = 0.2`, `sustained_abort_error_rad =
0.5` for 0.2 s, `immediate_abort_error_rad = 1.0`). Those are the follower's
existing values, not a widening beyond them. Such a series is a new series:
its own directory, its own simulated series with those gates, starting again
at H0.

## How the numbers are fixed

The numbers on this page (the H0 gate, the stop rules and the success
criterion) are proposals, and the owner is not sure that they are
appropriate. The study's reviewer has ruled how they are handled:

- The H0 gate is evaluated as written, and its outcome is reported together
  with the measured values.
- The numbers of stop rules S4 to S7 and of the H1 success criterion are
  fixed after H0, from what H0 measures (the non-repeatable level, the error
  above 3 Hz, the timing counters), and confirmed by the owner before the H1
  series starts. H2's numbers are fixed in the same way before H2 starts.
- A number is never changed during a sitting, or in the middle of a series,
  in order to keep going. A rule that stops a series ends that series;
  whether the number was wrong is decided offline, and a changed number
  applies to a new series, declared before it starts. (For S4, S5 and S6 in
  H2 this bullet is amended, as decided on 2026-11-19: see
  [a triggered S4, S5 or S6 in H2](#a-triggered-s4-s5-or-s6-in-h2).)

This follows the repository's rule that a tolerance or gate is never widened
as a remedy for a failing check, while the numbers remain the owner's to
set.

One criterion was restated before the first hardware run, on 2026-11-12:
"no deadline miss" in G1 and S2. The emulator rehearsal of the H0 command
lines showed that it cannot be met by construction, because homing's
home-error measurements are counted as deadline misses (each of the three
rehearsal runs reported one, in the cycle between the last `home_correction`
row and the first `offset_ramp` row). It is replaced by the
[missed-cycle check](#the-missed-cycle-check). This is the correction of a
criterion found to be ill-posed before any run, not a change made to get
past a failed check.

As run (noted 2026-11-19): the numbers of H1 were fixed from the second
series' H0 and approved by the owner "for now" on 2026-11-12
([the numbers as fixed](#the-h1-numbers-as-fixed)); those of H2, proposed
by the study's reviewer, were confirmed by the owner on 2026-11-19
([stage H2](#stage-h2-feedback-error-learning-and-the-transfer-check)). The
home tolerance changed between the first and the second series at the
owner's request, in the form this section sets for a changed number (a new
series, declared before it started); it is a widening, recorded as such
under [purpose and scope](#purpose-and-scope). It changed again, from 0.02
to 0.03 rad, for the third series, in the same form (a new series, declared
on 2026-11-19 before its first run), at the owner's request on the
reviewer's recommendation; this too is a widening, recorded as such under
[purpose and scope](#purpose-and-scope).

### A triggered S4, S5 or S6 in H2

The owner keeps the confirmed values of S4, S5 and S6 for H2, and asked on
2026-11-19 for a trigger of one of them to be handled flexibly, because they
may be too tight for this method (the owner's doubt). The study's reviewer
ruled how this is done, consistently with the rules above:

- the rule stops the series as written;
- the reviewer examines the logs and reports to the owner;
- for S4 and S5 only, one repeat of the stopped trial, with the same offset,
  is allowed when the logs show a cause outside the learning (for example a
  different home sequence). The repeat runs the same `offset_K.csv` into a
  bundle of its own, `trial_K.r` (its anatomy: `anatomy_K.r.json`). If it
  triggers no stop rule, the series continues, and the next update reads the
  repeat's log (with the same `offset_K.csv` and `weights_K.toml`); if it
  triggers a stop rule again, the series ends. At most one repeat per
  series. Both runs are kept and reported; the learning curve reports the
  repeat's RMS for that trial and states the first run's value beside it;
- otherwise, a changed setting or number applies to a new series directory,
  declared before its first run and started from the zero offset and zero
  weights; it may start in the same sitting. Like any series, it needs its
  own directory, its declaration in its notes before its first run, and its
  own simulated series first (precondition 8; it takes well under a minute
  offline);
- in this handling, the follower's own limits (offset 0.15 rad and
  0.5 rad/s, the tracking gates) are never changed.

S6 is read from the update's report before any motion, so a trigger there
stops the series before the new offset is run. No trial was run, so there is
nothing to repeat: the only continuation is a new series.

This amends, for H2, the bullet "A number is never changed during a
sitting…" above in one point: a new series with a changed setting or number
may start in the same sitting. Within a series a number is still never
changed. The one repeat is likewise an exception, for S4 and S5 in H2 only,
to the "no retry" of the [stop rules](#stage-h1-the-ilc-series); every other
stop rule ends the series as written.

## Stage H0: repeatability with a zero offset

H0 is the first hardware step, and also the first run of the offset-capable
follower on the arm. The owner approved it on 2026-11-12. It runs the zero
offset three times, with the first series' tightened tracking gates. It was
run on 2026-11-12: the first series did not complete it, and the second
series passed its gate ([results](#results)). A run that ends
`home_not_converged` falls under [home failures](#home-failures).

1. If the arm has just been powered on, or after any issue, perform the
   [opening steps](#opening-steps-at-power-on-and-after-any-issue) 1 to 5.

2. Write the zero offset:

    ```sh
    ./build/apps/x7_follow_learn init --follow-config "$series/follow.toml" \
      --output "$series/offset_0.csv"
    ```

3. Check it without opening the bus:

    ```sh
    ./build/apps/x7_follow --config "$series/follow.toml" \
      --offset "$series/offset_0.csv" --check
    ```

    Expect `command offset accepted: method zero, trial 0, max |delta| 0 rad,
    sha256 ...` and then `configuration and reference preflight passed`.

4. Three runs with that same zero offset, one at a time, into the bundles
   `zero_1`, `zero_2` and `trial_0` (the third run is H1's trial 0):

    ```sh
    ./build/apps/x7_follow --config "$series/follow.toml" \
      --offset "$series/offset_0.csv" --bundle "$series/zero_1"
    ```

    Conduct each run as in [conducting one run](#conducting-one-run): watch
    the `offset_ramp`, keep hands off for the first 2 s of the final hold,
    then support the arm from below and press Enter, as the bring-up page
    describes.

5. After each run, before the next, record in the notes: the exit status (0
   only when the status is `success`, the arm was released and the log is
   complete), the result line `follow hardware: STATUS, ...`, the `hardware
   timing:` line (stale submissions, deadline misses) and the `hardware
   faults:` line (read and write failures, maximum feedback age), read as the
   bring-up [troubleshooting](bringup.md#troubleshooting) explains them.
   Then run `anatomy` on that run's log (it is quick and offline) and read
   its missed-cycles line for the [missed-cycle check](#the-missed-cycle-check):

    ```sh
    uv run --project tools tools/follow_learnability.py anatomy \
      --json "$series/anatomy_zero_1.json" "$series/zero_1/hardware.csv"
    ```

    (`anatomy_zero_2.json` from `zero_2/hardware.csv`, and `anatomy_0.json`
    from `trial_0/hardware.csv`). Inspect the result and let the arm and
    servos settle before the next run. After `zero_1`, take the
    `params_P_first.toml` dump (opening step 6).

6. After the three runs (the logs are each bundle's `hardware.csv`):

    ```sh
    uv run --project tools tools/follow_learnability.py repeat \
      --json "$series/h0_repeat.json" "$series/zero_1/hardware.csv" \
      "$series/zero_2/hardware.csv" "$series/trial_0/hardware.csv"
    ```

**Gate to continue to H1** (*proposal*, predeclared; evaluated as written,
and its outcome reported with the measured values; every criterion must
hold):

| | Criterion | Read from |
|---|---|---|
| G1 | every run: status `success`, exit status 0, no `warning:` line, no stale submission, no read or write failure, and the [missed-cycle check](#the-missed-cycle-check) passes (restated 2026-11-12, before any run) | each run's console lines; its `anatomy` missed-cycles line |
| G2 | non-repeatable error at most 3 mrad RMS over all 8 joints | `repeat`, row `all`, column `rms(r)` |
| G3 | non-repeatable error at most 20 % of the repeatable error | `repeat`, row `all`, `rms(r)` against `debiased` |
| G4 | initial-state spread within the homing tolerance, 0.01 rad (as written, and as applied in both series; noted 2026-11-19: the second series ran with a homing tolerance of 0.02 rad, see [settings](#settings)) | `repeat`, row `all`, column `q0 spread` |
| G5 | nothing unusual seen or heard | the operator |

A G1 failure is a failed run: stop the series and investigate as the bring-up
page says (a run that ends `home_not_converged` falls under
[home failures](#home-failures)). A tracking-gate trip is a G1 failure too (the status is
`tracking_error` and the run ends in its abort hold): the first series stops
there and does not continue to H1. If the trip came without a fault, the next
series may be declared with the baseline bundle's gates, as
[settings](#settings) describes. If G2, G3 or G4 fails, stop: the study's
premise, a repeatable error, does not hold in position mode, and that is
itself the result.

Even if nothing else is run, H0 delivers the first position-mode
repeatability measurement on this arm. The existing one is from
current-based position mode on another (planned) reference (theory note
[evidence](../theory/learning-control.md#evidence), provenance B).

## Stage H1: the ILC series

H1 starts only after H0 has passed its gate and been reviewed, and after the
owner has confirmed the numbers of S4 to S7 and of the success criterion,
fixed from what H0 measured
([how the numbers are fixed](#how-the-numbers-are-fixed)). It was run on
2026-11-12 in the second series, with the numbers in
[the H1 numbers as fixed](#the-h1-numbers-as-fixed); the result is in
[results](#h1-of-the-second-series). A run that ends `home_not_converged`
falls under [home failures](#home-failures), not under S1.

Trial 0 is the third H0 run (`trial_0`, zero offset): no extra run is needed,
and its log, `trial_0/hardware.csv`, with `offset_0.csv`, is what the first
update reads. Then, for `k` = 1 to 5, one trial at a time:

1. **Update** from the previous trial's log and offset:

    ```sh
    k=1   # the trial about to run; the update reads trial k - 1
    ./build/apps/x7_follow_learn ilc --config "$series/learn.toml" \
      --follow-config "$series/follow.toml" \
      --log "$series/trial_$((k - 1))/hardware.csv" \
      --offset "$series/offset_$((k - 1)).csv" \
      --output "$series/offset_$k.csv" --report "$series/report_$k.toml"
    ```

    Read the report before anything else: `measured_trial` is `k - 1` and
    `output_trial` is `k`; `tail_samples` is 200 (fewer means the hold was
    cut short and the update read a different record from the simulated
    one: stop); `[tracking] aggregate_rms_rad`; `[offset] max_abs_rad` and
    `max_rate_rad_s` per joint and `aggregate_max_rate_rad_s` (stop rule S6);
    `[ilc] step_clamped` and `abs_clamped` per joint (stop rule S7); and the
    `[[input]]` paths and hashes name the expected log and offset. The
    printed table shows the same per-joint values (columns
    `offset_max_rate_rad_s`, `step_clamped`, `abs_clamped`), and its last line
    is `offset max rate of trial K: X rad/s over all 8 joints`.

2. **Check** the new offset without opening the bus:

    ```sh
    ./build/apps/x7_follow --config "$series/follow.toml" \
      --offset "$series/offset_$k.csv" --check
    ```

    It must print `command offset accepted: method ilc, trial K, ...` with
    this `k` and the SHA-256 the update printed for `offset_$k.csv`.

3. **Run** it, conducted as in [conducting one run](#conducting-one-run):

    ```sh
    ./build/apps/x7_follow --config "$series/follow.toml" \
      --offset "$series/offset_$k.csv" --bundle "$series/trial_$k"
    ```

4. **Record** the console lines as in H0 step 5, the operator's observations,
   and the anatomy, whose missed-cycles line is read for S2:

    ```sh
    uv run --project tools tools/follow_learnability.py anatomy \
      --json "$series/anatomy_$k.json" "$series/trial_$k/hardware.csv"
    ```

    Evaluate the stop rules before the next update.

In the rules, `RMS_k` is trial `k`'s aggregate tracking RMS over all 8 joints
and `HF_k` the aggregate RMS of its error above 3 Hz. `anatomy` prints both
on one line per log, `aggregate RMS e: 8 joints X mrad, arm 0-6 Y mrad; above
3 Hz: 8 joints Z mrad, arm 0-6 W mrad` (`RMS_k` is X, `HF_k` is Z), and
writes them to its JSON as `aggregate.all.e_rms_rad` and
`aggregate.all.e_rms_above_split_rad` (the arm-joint values under
`aggregate.arm`). The per-joint values above 3 Hz are its table's `>3Hz`
column and each joint's `e_rms_above_split_rad`. The report of the update
that reads trial `k` gives `RMS_k` again, as `aggregate_rms_rad`.

**Stop rules** (the numbers of S4 to S7 are *proposals*, fixed after H0 and
confirmed by the owner before the series, then predeclared). Each rule ends
the series: no retry, no changed setting and no changed number; whether a
number was wrong is decided offline, for a new series (in H2, a triggered
S4, S5 or S6 is handled as
[a triggered S4, S5 or S6 in H2](#a-triggered-s4-s5-or-s6-in-h2) sets). S6 and S7 are read
from the update's report, so they stop the series before the new offset is
run.

| | The series stops when | Read from |
|---|---|---|
| S1 | the run does not end in `success` with exit status 0 (a tracking-gate trip included), or it printed a `warning:` line | the run's console lines |
| S2 | any stale submission or read or write failure, or the [missed-cycle check](#the-missed-cycle-check) fails (restated 2026-11-12, before any run; as in H0, a missed cycle in `offset_ramp`, tracking or the first 200 hold rows is beyond what H0 allowed) | `hardware timing:`, `hardware faults:`; the `anatomy` missed-cycles line |
| S3 | the tool refuses an update (a limit, an integrity check); the limits are never edited to get past a refusal | the update's exit status and message |
| S4 | `RMS_k` exceeds `RMS_(k-1)` by more than twice the non-repeatable RMS measured in H0 | `anatomy`; `h0_repeat.json` |
| S5 | `HF_k` exceeds 1.5 times `HF_0`, or on any single joint the above-3 Hz RMS exceeds twice trial 0's | `anatomy` |
| S6 | the new offset's maximum rate exceeds 0.45 rad/s | the report's `[offset] aggregate_max_rate_rad_s` |
| S7 | `abs_clamped` is nonzero on any joint in any update, or `step_clamped` is nonzero on any joint in any update after the first | the report's `[ilc]` table |
| S8 | the operator sees or hears anything the plain follower did not do (vibration, noise, a joint hunting) | the operator |

S5 exists because the simulation's over-aggressive case showed that the
aggregate RMS alone does not reveal growing high-frequency content (see the
[simulation acceptance](../theory/learning-control.md#simulation-acceptance)).
S6 is 90 % of the 0.5 rad/s rate limit; `aggregate_max_rate_rad_s` is the
largest of the per-joint maximum rates. In the simulation of this reference
the nominal setting settled at 0.33 rad/s, and at 0.40 rad/s with joint
friction on, so a lower threshold could stop a healthy series. S7 watches the
two clamps of the ILC update. A nonzero `abs_clamped` means the offset has
reached its 0.15 rad limit: in the simulation of this reference that happened
only with a servo half as stiff as assumed, and the error then stopped
falling. The trial-step clamp acted in the simulation only in the first
update, on 50 samples of the elbow; a nonzero `step_clamped` in the first
update is therefore expected and is recorded, not a stop. On S8 the bring-up
page's stop procedure applies at once: cut power.

**After a stop** the series ends. If the owner wishes, the last accepted
offset (that of the last trial no rule stopped) may be re-run once, into a
bundle of its own (`confirm_K`), to confirm that it is still good; it is not a
trial, and nothing is updated from it. After an S8 stop or a power cut,
nothing is re-run in that sitting. Analysis happens offline.

**Success criterion** (*proposal*, fixed after H0 and confirmed by the owner
before the series, then predeclared): no stop rule triggered;
`RMS_0 > RMS_1 > RMS_2 > RMS_3`; and `RMS_5` at most one third of `RMS_0`.

The expectation, stated honestly: on the archived data the repeatable error
was about 18 mrad against 1 mrad non-repeatable (provenance B), but in
current-based position mode on another reference. A clear improvement is
plausible; the floor on the arm, in position mode on this reference, is
unknown.

### The H1 numbers as fixed

Fixed from what the second series' H0 measured
([H0 of the second series](#h0-of-the-second-series)) and approved by the
owner "for now" on 2026-11-12 at 23:55, before trial 1. S1 to S3 and S8 are
as written above.

| | Fixed for the second series | Derived from |
|---|---|---|
| S4 | `RMS_k` exceeds `RMS_(k-1)` by more than 1.5 mrad | twice the non-repeatable RMS of H0, 0.750 mrad |
| S5 | `HF_k` exceeds 1.18 mrad, or on a single joint the above-3 Hz RMS exceeds max(2 times that joint's trial-0 value, 1.0 mrad) | 1.5 times `HF_0` (0.788 mrad); the 1.0 mrad floor settles the open point that the per-joint part could trigger on noise alone on a joint with almost no error above 3 Hz |
| S6 | the new offset's maximum rate exceeds 0.45 rad/s | as proposed |
| S7 | as written | as proposed |
| Success | no stop rule triggered; `RMS_0 > RMS_1 > RMS_2 > RMS_3`; `RMS_5` at most 6.78 mrad | one third of `RMS_0` (20.340 mrad) |

The learn configuration is that of precondition 6: `[ilc] phi = 0.5`, every
other key at the example's default (`psi_s` 0, advance 0.05 s, 2 Hz
zero-phase low-pass, trial-step clamp 0.05 rad, value clamp 0.15 rad).

## Stage H2: feedback-error learning and the transfer check

The owner wants H2 (2026-11-12). It comes after H1: it starts only after H1
has been run and reviewed, with its numbers fixed before it starts in the
same way as H1's ([how the numbers are fixed](#how-the-numbers-are-fixed)).
H1 has been run and reviewed ([results](#h1-of-the-second-series)). H2's
numbers were confirmed by the owner on 2026-11-19 (below), and H2 was run on
the arm on 2026-12-11 in the third series; after the sitting the owner set
its stop rules aside for that series ([results](#h2-of-the-third-series),
[the stop rules in the third series](#the-stop-rules-in-the-third-series)).

**Where it runs.** H2 was prepared on 2026-11-13 for a later sitting of the
second series, in that series' directory under `fel/`. As decided on
2026-11-19, it runs instead in a third series,
`learning-fel-20261119-220423`: a directory of its own, with the flat layout
of precondition 4 (no `fel/` level) and its own `follow.toml`. The follow
configuration is fixed within a series (precondition 5), so the changed home
tolerance needs a new series: the third series' `follow.toml` is the second
series' file with `[home] tolerance_rad = 0.03`, the only changed key
([the home sequence and the third series' tolerance](#the-home-sequence-and-the-third-series-tolerance)).
Its `reference.zvs` has the same SHA-256 as the second series' reference.
The second series is closed: nothing further runs in it, and its `fel/`
stays as preparation only. The third series' notes hold the declarations of
2026-11-19, written before its first run.

**The bus speed and the operating mode.** Since 2026-11-28 the arm's bus runs
at 4 Mbps: that day the servos' Baud Rate registers were switched from 3 Mbps
to 4 Mbps (all eight verified), and this branch follows in commit `977a58d`
(the configurations, the defaults and the emulated servos' register). The
third series' parameter dumps therefore read `baud_rate = 6` where the dumps
of the first two series read 5; this is expected, is recorded in the third
series' notes, and is not a stop. Between the second series and H2 the arm
was also used in current mode (operating mode 0) by work outside this study,
so the `before` dump of H2's opening can read `operating_mode = 0` while the
dumps after a follower run read 3, as the paragraph after
[opening step 6](#opening-steps-at-power-on-and-after-any-issue) allows.

H2 has its own learn configuration and its own simulated series (the loop of
precondition 8 with `fel` in place of `ilc`, as
[a learning loop in simulation](../guide/usage.md#a-learning-loop-in-simulation)
describes; in the third series' `sim/`, below), and the same stop rules
except S7: feedback-error learning has no clamps (an offset outside the
limits is refused, which is S3), and its report has a `[fel]` table instead
of `[ilc]`. A run that ends `home_not_converged` falls under
[home failures](#home-failures).

**Before any further hardware run**, H2 included, the binaries are rebuilt
and the full test suite is rerun at the branch head, which has moved past
`d06bf09`, the commit of the H0 and H1 runs (precondition 2). The build
stamps the commit into the binaries, so the rebuild and the full suite
follow this page's last commit before the sitting; the new commit and its
test result are therefore recorded in the third series' notes, not on this
page.

Settings: `learn-fel.toml` is a copy of
`config/follow_learn_example.toml` with

```toml
[fel]
step = "least-squares"
gain = 0.5

[fel.regressors]
smooth_sigma_s = 0.25
```

and every other key at its default. Five updates, as in H1. The third
series' `learn-fel.toml` is byte-identical to the second series'
`fel/learn-fel.toml`. These settings were kept on 2026-11-19, after the
rough search described below.

The regressor smoothing is set from the hardware log of H1's trial 0
(`trial_0/hardware.csv`). The value proposed earlier, 0.12 s, came from the
simulation of this reference, where the default smoothing (0.04 s) ran into
the offset rate limit and 0.12 s kept the offset's rate at 0.36 rad/s; it is
superseded. One least-squares update at gain 1 on the hardware log gives the
offset the series would converge to; for each smoothing (*offline
predictions from one log, not results*):

| `smooth_sigma_s` | Offset max rate | Against the 0.5 rad/s limit | Predicted converged aggregate RMS |
|---|---|---|---|
| 0.12 s | 0.518 rad/s (elbow) | refused | |
| 0.16 s | 0.507 rad/s | refused | |
| 0.20 s | 0.419 rad/s | passes | 3.93 mrad |
| 0.25 s | 0.324 rad/s | passes | 3.99 mrad |
| 0.30 s | 0.252 rad/s | passes | 4.14 mrad |

**The rough search of 2026-11-19** (*simulation and one-log predictions,
never hardware evidence*). It tried 20 settings offline, each with a
simulated series of five updates (the same follow configuration and
reference) and a what-if on the second series' `trial_0/hardware.csv` (one
update at the setting, and one at gain 1, which gives the offset the series
converges to). The files are kept in the second series directory under
`fel/settings_search_20261119/` (`sweep.py`, `results.json`, `table.txt`).
Simulated aggregate RMS of six of the settings, least-squares step (trial 0
is 24.236 mrad in every case):

| Gain | `smooth_sigma_s` | Trial 1 [mrad] | Trial 2 [mrad] | Trial 3 [mrad] | Trial 4 [mrad] | Trial 5 [mrad] |
|---|---|---|---|---|---|---|
| 0.3 | 0.25 s | 17.20 | 12.38 | 9.12 | 7.02 | 5.70 |
| 0.5 | 0.20 s | 12.46 | 6.89 | 4.53 | 3.71 | 3.46 |
| 0.5 | 0.25 s | 12.60 | 7.21 | 5.02 | 4.31 | 4.11 |
| 0.5 | 0.30 s | 12.73 | 7.49 | 5.45 | 4.80 | 4.63 |
| 0.7 | 0.25 s | 8.24 | 4.60 | 4.10 | 4.03 | 4.03 |
| 1.0 | 0.25 s | 4.23 | 4.03 | 4.03 | 4.03 | 4.03 |

- **The gain sets only the speed:** for a given smoothing every gain settles
  at the same level (in the simulation, 3.36, 4.03 and 4.56 mrad at 0.20,
  0.25 and 0.30 s).
- **The smoothing sets the settled level and the offset rate:** on the
  hardware log, see the what-if table above.
- **0.25 s rather than 0.20 s:** 0.20 s is predicted to gain 0.06 mrad on
  hardware and leaves 0.03 rad/s under the 0.45 rad/s of S6; 0.25 s leaves
  0.13 rad/s.
- **Gain 0.5:** the success criterion asks for `RMS_0 > RMS_1 > RMS_2 >
  RMS_3`. At gain 0.7 the simulated step from trial 2 to trial 3 is
  0.5 mrad, and at gain 1.0 it is zero, against the 0.750 mrad
  non-repeatable RMS of H0, so noise alone could break the criterion; at
  gain 0.5 the step is 2.2 mrad, and trial 5 is within 0.1 mrad of the
  settled level. The first offset on hardware is also smaller: at most
  51 mrad and 0.162 rad/s at gain 0.5, against 71 mrad and 0.227 rad/s at
  gain 0.7 (predictions from the log).
- **The other keys tried** change the simulated trial-5 RMS by less than
  0.05 mrad (4.08 to 4.15 mrad, against 4.11): `advance_s` 0.03 and 0.08
  (default 0.05), `error_lead_s` 0.05 (default 0), `error_smooth_sigma_s` 0
  and 0.10 (default 0.04), and `ridge` 1e-3 (default 1e-6).
- **The normalised-gradient step** at gain 0.5 settles higher (4.60 mrad at
  trial 5) with a larger offset rate; at gain 1 the tool refuses it (gain
  times the largest eigenvalue of the normalised regressor Gram matrix is at
  least 2).

**H2's numbers** (proposed by the study's reviewer, *confirmed by the owner
on 2026-11-19*), fixed before H2 starts in the same way as H1's. S1 to S3
and S8 are as written for H1.

| | Confirmed for H2 |
|---|---|
| S4 | `RMS_k` exceeds `RMS_(k-1)` by more than 1.5 mrad (twice 0.750 mrad, the non-repeatable RMS of the H0 of 2026-11-12 in the second series) |
| S5 | `HF_k` exceeds 1.5 times `HF_0`, or on a single joint the above-3 Hz RMS exceeds max(2 times that joint's value in trial 0, 1.0 mrad), with the third series' own `trial_0` |
| S6 | the new offset's maximum rate exceeds 0.45 rad/s |
| S7 | not applicable |
| Success | no stop rule triggered; `RMS_0 > RMS_1 > RMS_2 > RMS_3`; `RMS_5` at most half of `RMS_0` |

A triggered S4, S5 or S6 stops the series as written, and is then handled as
[a triggered S4, S5 or S6 in H2](#a-triggered-s4-s5-or-s6-in-h2) sets. What
result of the transfer check (step 3) counts is decided after H2; the check
is not part of the H2 sitting. *As run (noted 2026-12-11):* after the
sitting the owner set these stop rules and the success statement aside for
the third series
([the stop rules in the third series](#the-stop-rules-in-the-third-series)).

**The simulated series** of the third series (its `sim/`, precondition 8
with `fel`; *simulation, never hardware evidence*): aggregate RMS 24.236,
12.605, 7.207, 5.024, 4.314 and 4.110 mrad over trials 0 to 5; above 3 Hz
0.745 to 0.662 mrad; offset maximum rate 0.081, 0.126, 0.151, 0.163 and
0.170 rad/s over updates 1 to 5; all five updates accepted, no gate
warning. It meets the confirmed numbers: the RMS falls at every trial,
4.110 mrad is at most half of 24.236 mrad, and the rate stays below
0.45 rad/s. Its six logs are byte-identical to those of the second series'
`fel/sim`: the home tolerance does not act in the simulation.

1. **Trial 0 and the optional repeatability runs.** As confirmed, trial 0 is
   a new zero-offset run of the third series, into `trial_0`, so that S4 and
   S5 compare against the same sitting. The reviewer recommends, and the
   owner may skip, two more zero-offset runs before it: `zero_1`, `zero_2`,
   then `trial_0`, and `repeat` on the three, as in H0 steps 4 to 6 (with
   `anatomy_zero_1.json`, `anatomy_zero_2.json` and `h0_repeat.json`). They
   give the day's non-repeatable level, which the reviewer needs to judge a
   triggered S4 fairly. They do not reopen the H0 gate and do not by
   themselves change the confirmed numbers; if the day's non-repeatable RMS
   is above 0.750 mrad, the reviewer reports it and the owner decides S4
   before trial 1.

    ```sh
    ./build/apps/x7_follow_learn init --follow-config "$series/follow.toml" \
      --output "$series/offset_0.csv"
    ./build/apps/x7_follow_learn init-weights --config "$series/learn-fel.toml" \
      --output "$series/weights_0.toml"
    ./build/apps/x7_follow --config "$series/follow.toml" \
      --offset "$series/offset_0.csv" --check
    ./build/apps/x7_follow --config "$series/follow.toml" \
      --offset "$series/offset_0.csv" --bundle "$series/trial_0"
    ```

    Here `$series` is the third series directory. The first two commands
    were done in the preparation (2026-11-19): the directory holds
    `follow.toml`, `learn-fel.toml`, `reference.zvs`, `offset_0.csv` and
    `weights_0.toml`, which are not written again (`offset_0.csv` and
    `weights_0.toml` have the same SHA-256 as the second series' `fel/`
    files), and the check with `offset_0.csv` passed then. What remains at
    the H2 sitting is the check and the run, with the optional runs before
    it. The run is conducted as in [conducting one run](#conducting-one-run)
    and recorded as in H0 step 5, with its `anatomy` written to
    `anatomy_0.json`.

2. For `k` = 1 to 5, the H1 cycle with this update in step 1, and every path
   in the third series directory (offsets, weights, reports, the bundles
   `trial_$k`, the `anatomy` files `anatomy_$k.json`):

    ```sh
    ./build/apps/x7_follow_learn fel --config "$series/learn-fel.toml" \
      --follow-config "$series/follow.toml" \
      --log "$series/trial_$((k - 1))/hardware.csv" \
      --offset "$series/offset_$((k - 1)).csv" \
      --weights "$series/weights_$((k - 1)).toml" \
      --output-weights "$series/weights_$k.toml" \
      --output "$series/offset_$k.csv" --report "$series/report_$k.toml"
    ```

3. The transfer check: a later step, not part of the H2 sitting, and only if
   all five updates ran without a stop. It needs a second taught reference,
   screened offline first; if it is run, its files live in the third series
   directory (paths without `fel/`). The second taught reference gets
   `follow-b.toml` (as `follow.toml`, with its own reference and the
   `[reference_processing]` of its own archived baseline run). Simulate both
   of its runs first; then write its zero offset and apply the trained
   weights to it:

    ```sh
    ./build/apps/x7_follow_learn init --follow-config "$series/follow-b.toml" \
      --output "$series/b_offset_zero.csv"
    ./build/apps/x7_follow_learn synth --config "$series/learn-fel.toml" \
      --weights "$series/weights_5.toml" \
      --follow-config "$series/follow-b.toml" \
      --output "$series/b_offset_synth.csv"
    ```

    `synth` writes no report; its printed line `offset max rate of trial K:
    X rad/s over all 8 joints` gives the synthesized offset's rate for S6.
    Check both offsets as in H1 step 2, run the zero offset (bundle
    `b_zero`), then the synthesized one (`b_synth`), and compare their
    aggregate tracking RMS with `anatomy`. S1, S2, S6 and S8 apply as in H1,
    and S5 with the zero-offset run of the second reference in place of
    trial 0.

    *As run (noted 2026-12-11; the study's reviewer's ruling):* the
    transfer check was not run. The third series is closed, so if the owner
    wants the check, it runs as a new series of its own, declared before
    its first run. With the stop rules set aside by the owner for the third
    series
    ([the stop rules in the third series](#the-stop-rules-in-the-third-series)),
    the condition of this step (all five updates without a stop) is neither
    met nor failed; whether the check runs is the owner's open decision
    ([open decisions](#open-decisions-for-the-owner)).

The simulation flatters this scheme. On hardware logs recorded without an
offset, the same regressors predicted a held-out trajectory's error only to a
mean baseline-to-residual ratio of 2.47 (theory note
[evidence](../theory/learning-control.md#evidence)), an offline prediction,
not a closed-loop result. The gain to expect from H2, and from the transfer
in particular, is modest.

The expectation, stated honestly: feedback-error learning should settle near
4 mrad on this reference (the rough search's prediction, from simulation and
one log), above the 2.1 mrad the ILC series reached, since it fits six
weights per joint. What it offers instead is the transfer to another
motion, which is not tested in the H2 sitting.

## Results

The stages run so far are recorded here, in one section before the
[records](#records) rather than under each stage, because the first series
ended in H0 and its finding shaped the second series. The numbers come from
the sitting notes, each bundle's `result.toml`, and the `repeat`, `anatomy`
and update-report files of the series directories, which the
[data archive manifest](../records/data-archive.md) lists. Aggregate RMS
values are over all 8 joints; the worst home and tracking errors are those
the result line reports, as each bundle's `result.toml` holds them. As run,
the second series' `anatomy` files are named `anatomy_zero_1.json`,
`anatomy_zero_2.json` and `anatomy_trial_K.json` (H0 step 5 and H1 step 4
name them `anatomy_0.json` and `anatomy_K.json`); the third series uses the
names of the steps.

### The first series and the home tolerance

`learning-ilc-20261112-224931`, 2026-11-12 23:30 to 23:37, operator: the
owner; binaries and procedure at the reviewed commit `d06bf09` (683/683
tests); `[home] tolerance_rad = 0.01`. The opening steps were done once, at
power-on (`params_1_before.toml`). Five zero-offset runs; the statuses are
from each bundle's `result.toml`, and the console lines were not recorded:

| Run | Status | Worst home error [mrad] | Worst tracking error [mrad] |
|---|---|---|---|
| `zero_1` | `home_not_converged` | 15.3 (elbow) | none (stopped before tracking) |
| `zero_1.1` | `success` | 7.7 | 103.6 |
| `zero_2` | `home_not_converged` | 19.9 (elbow) | none (stopped before tracking) |
| `zero_2.1` | `home_not_converged` | 21.5 (elbow) | none (stopped before tracking) |
| `zero_2.2` | `success` | 9.2 | 104.8 |

The runs were repeated where the procedure said stop: a run that does not
end in `success` fails G1, and a G1 failure stops the series.

**The finding: the elbow sticks at home.** From the reviewer's offline
analysis: after the first +50 mrad home correction the elbow (canonical
joint 3) rests 7.7 to 13.8 mrad low; further corrections, of 12 to 16 mrad
each, do not move it until about +30 mrad has accumulated, and then it slips
to 15 to 21 mrad high and sticks again. The 10 mrad home tolerance lies
inside that stick-slip band, so whether homing converged depended on where
the joint came to rest.

**The H0 gate as written.** G1 not met: three runs did not end in
`success`, and the runs were repeated where the procedure says stop. G2, G3
and G4 held on the two successful runs only, not on three
(`h0_repeat_2runs.json`): non-repeatable error 0.82 mrad against a
repeatable 19.76 mrad (debiased), that is 4.2 %, and initial-state spread
3.07 mrad. Each of the two runs had 4 missed cycles, all in
`home_correction`. H0 was therefore not complete, and the series was closed
without a learning trial. The dumps `params_1_before.toml`,
`params_1_first.toml` (taken after the last run, not after the first) and
`params_1_after.toml` are byte-identical: the recorded fields are equal.

**Closure and the second series' declared changes.** The owner asked on
2026-11-12 for the home gate to be relaxed. As
[how the numbers are fixed](#how-the-numbers-are-fixed) requires, the change
applies to a new series, declared in its notes before its first run (the
value is the reviewer's proposal; the owner operated the series with it):

- `[home] tolerance_rad = 0.02` (first series: 0.01); `strict` stays true and
  `correction_retries` stays 5; everything else is identical to the first
  series, the tightened tracking gates included;
- the rule for [home failures](#home-failures).

### H0 of the second series

`learning-ilc-20261112-234148`, 2026-11-12 23:46 to 23:48, in the same
power-on session as the first series (its opening steps and first dumps are
in the first series' directory), operator: the owner, at the same commit
`d06bf09`. Three zero-offset runs, all `success` with exit status 0 at the
first attempt; no `warning:` line; 0 stale submissions and 0 read or write
failures; 2 missed cycles per run, both in `home_correction`, none in
`offset_ramp`, tracking or the first 200 hold rows (console count 2, log
total 2).

| Run | Worst home error [mrad] | Worst tracking error [mrad] | Aggregate RMS [mrad] | Above 3 Hz [mrad] | Max feedback age [ms] |
|---|---|---|---|---|---|
| `zero_1` | 13.8 | 106.0 | 19.854 | 0.764 | 0.229 |
| `zero_2` | 12.3 | 106.7 | 20.054 | 0.767 | 0.286 |
| `trial_0` | 13.8 | 108.5 | 20.340 | 0.788 | 0.274 |

`repeat` (`h0_repeat.json`): repeatable error 20.070 mrad (debiased),
non-repeatable 0.750 mrad (3.7 %), initial-state spread 1.534 mrad.

| | Verdict | Measured |
|---|---|---|
| G1 | met (restated form) | as above |
| G2 | met | 0.750 mrad, limit 3 mrad |
| G3 | met | 3.7 %, limit 20 % |
| G4 | met | 1.5 mrad, against the 10 mrad of G4 as written; also inside the second series' 0.02 rad |
| G5 | met | confirmed by the owner at 23:55: nothing unusual in the three runs |

### H1 of the second series

Trial 0 is H0's third run; trial K ran `offset_K.csv`, computed from trial
K - 1. The [numbers as fixed](#the-h1-numbers-as-fixed) were approved at
23:55; trial 5 ran at 00:08 on 2026-11-13.

| Trial | Worst home error [mrad] | Worst tracking error [mrad] | Aggregate RMS [mrad] | Above 3 Hz [mrad] | Hand error RMS [mm] | Hand error max [mm] |
|---|---|---|---|---|---|---|
| 0 | 13.8 | 108.5 | 20.340 | 0.788 | 23.88 | 40.10 |
| 1 | 15.3 | 58.6 | 10.145 | 0.753 | 11.66 | 20.55 |
| 2 | 13.8 | 39.8 | 6.011 | 0.719 | 6.71 | 14.07 |
| 3 | 16.9 | 32.0 | 3.853 | 0.766 | 3.97 | 10.99 |
| 4 | 15.3 | 23.1 | 2.658 | 0.771 | 2.62 | 6.79 |
| 5 | 16.9 | 21.0 | 2.094 | 0.780 | 1.91 | 6.24 |

**Verdict: the success criterion is met.** The aggregate RMS fell at every
trial (trials 0 to 3 required), and `RMS_5` = 2.094 mrad is at most
6.78 mrad; `RMS_5 / RMS_0` = 0.103.

**Stop rules: none triggered** in any trial, and every trial ran at the
first attempt (no home failure). Every run: exit status 0, 0 stale
submissions, 0 read or write failures, 2 missed cycles, both in
`home_correction`. Trial 1 had one host scheduling hiccup (maximum feedback
age 0.998 ms, wake lateness up to 2.4 ms, period up to 12.35 ms), inside the
rules.

- **Per joint**, the elbow (joint 3) carries the largest error throughout.
  RMS of joints 0 to 7 in trial 1: 6.3, 9.9, 3.8, 24.8, 3.0, 6.9, 1.1,
  0.2 mrad; in trial 5: 1.76, 1.83, 1.22, 4.52, 1.28, 2.12, 0.73, 0.23 mrad.
- **The offsets.** Update 1: maximum 50 mrad (elbow), the trial-step clamp on
  12 samples (which S7 allows in the first update), maximum rate
  0.147 rad/s. Update 2: maximum 73.4 mrad (elbow), maximum rate
  0.220 rad/s, no clamp. Updates 3, 4 and 5: maximum 85, 92 and 96 mrad,
  rate 0.258, 0.278 and 0.286 rad/s, no clamp.
- **The hand error** is the distance between the tool (TCP link) position of
  the logged joint angles and that of the reference, by the forward
  kinematics of the repository's model, along a hand path of 1.108 m. It is
  a computed quantity, not a measurement of the hand.
- **Servo parameters.** The dumps after H0 (`params_1_after_h0.toml`) and
  after H1 (`params_1_after_h1.toml`) are byte-identical to those of the
  first series: the recorded fields are equal.
- **The simulated series** of the same configuration (the series' `sim/`,
  precondition 8), *simulation, quoted for comparison only and never as
  hardware evidence*: 24.236, 12.267, 6.334, 3.496, 2.251, 1.810 mrad.
- **Replays.** After H1 the owner replayed the stored offsets for a video
  (`replay-20261113-002542/trial_0`, and `replay-20261113-002953/trial_0`
  to `trial_5`, all `success`). They are not part of the result. With the
  same offsets, 15 to 20 minutes after H1, `replay-20261113-002953/trial_0`
  to `trial_5` gave an aggregate RMS of 20.148, 10.844, 6.746, 4.777, 3.579
  and 3.456 mrad (`replay-20261113-002542/trial_0`: 20.107 mrad): the
  replays of trials 1 to 4 ran 0.7 to 0.9 mrad higher than the originals,
  and that of trial 5, whose home sequence differed
  ([below](#the-home-sequence-and-the-third-series-tolerance)), 1.36 mrad
  higher. The same offset therefore did not give the same error 15 to
  20 minutes later to better than about 1 mrad, which is not far below the
  1.5 mrad of S4: one reason the owner asked for S4 to be handled flexibly
  in H2.

**Limits of the claim.** One reference, one sitting, one arm, five updates.
The error above 3 Hz did not fall (0.79 to 0.78 mrad): the method does not
act there. No transfer to another motion was tested. The offset is valid
only for this reference, rate and mode.

### The home sequence and the third series' tolerance

An offline analysis of 2026-11-19; nothing ran on the arm that day. It reads
every `hardware.csv` of both series, replays included: 20 runs (the first
series' five; the second series' eight H0 and H1 runs, `zero_1`, `zero_2`
and `trial_0` to `trial_5`, where `trial_0` is both H0's third run and H1's
trial 0; and its seven replays). Its files are kept in the second series
directory under `home_tolerance_20261119/`; they are derived, not hardware
telemetry, and are not listed in the manifest ([records](#records)).

**What homing does** (from the follower's source,
`apps/follow/follow_run.hpp`): after the move home it settles and measures
the home error; when the error exceeds the tolerance it applies a correction
(each correction step clamped to 0.05 rad, accumulated up to 0.15 rad),
settles and measures again, up to `correction_retries` times. In all 20 runs
the first measurement was far outside any tolerance (the elbow 52 to
114 mrad low), so every run applied at least one correction, and the first
correction on the elbow was always the clamped 50 mrad.

**Where the elbow rests.** After that first correction the elbow (canonical
joint 3) rested 7.7 to 23.0 mrad low over the 20 runs, and 12.3 to 23.0 mrad
low in the second series (the reading flickers by one encoder step,
1.5 mrad, between rows). The second series' 0.02 rad tolerance lies inside
this range.

- The eight H0 and H1 runs of the second series all passed at that first
  check after one correction, with the elbow 12.3 to 16.9 mrad low (the
  worst home errors tabulated above).
- Six of the seven replays passed there too (elbow 15.3 to 18.4 mrad low).
  One did not: `replay-20261113-002953/trial_5` rested at 23.0 mrad low,
  took two further corrections, and the elbow slipped to 0.0 mrad; the run
  then passed, with its worst home error, 4.6 mrad, on joint 1.
- Six runs applied further corrections: the five of the first series, with
  its 0.01 rad tolerance, and that replay. In four of them the elbow then
  slipped by 23 to 35 mrad: to 15.3, 19.9 and 21.5 mrad high in the first
  series' three failed runs, and to 0.0 mrad in the replay. In the other
  two, the first series' two successful runs, it moved by 1.5 and 4.6 mrad,
  to 6.1 and 7.7 mrad low.

A tolerance inside the resting range therefore makes the start posture less
repeatable, not more: the further corrections are what move the elbow to the
other side. With 0.03 rad, every one of the 20 recorded runs would have
passed at the first check after one correction, with a margin of 7 mrad above
the worst (23.0 mrad). For the eight H0 and H1 runs the commands would have
been exactly those that ran (each passed its first check below 20 mrad), so
H1's result does not depend on the choice between 0.02 and 0.03 rad.

**Joint 1.** The shoulder pitch (canonical joint 1) also rests away from home
at that first check: 7.7 to 13.8 mrad high in sixteen runs, and 10.7 to
13.8 mrad low in four (the first series' `zero_2.1`; `trial_2`;
`replay-20261113-002953/trial_0`; `replay-20261113-002953/trial_5`). All
other joints ended homing within 5 mrad. Where the same offset ran from both
sides of joint 1, joint 1's tracking RMS was 19.70 mrad in `trial_0` against
19.72 mrad in `replay-20261113-002953/trial_0`, and 5.94 mrad in `trial_2`
against 5.62 mrad in `replay-20261113-002953/trial_2`. The H1 learning curve
stayed monotonic through `trial_2`.

**The hand displacement** for a joint error at home, by the forward
kinematics of the repository's model at this reference's home posture
(*computed, not a measurement of the hand*):

| Joint error | All seven arm joints at the limit, worst signs | Elbow alone |
|---|---|---|
| 0.01 rad | 12.1 mm | 3.5 mm |
| 0.02 rad | 24.1 mm | 6.9 mm |
| 0.03 rad | 36.2 mm | 10.4 mm |

Along the whole reference the same worst case is at most 24.7 mm (0.02 rad)
and 37.0 mm (0.03 rad). In the 20 recorded runs the hand displacement of the
actual home error, computed in the same way, was 2.2 to 3.6 mm in most runs,
5.3 to 8.7 mm in the first series' three failed runs, and 10.3 and 12.3 mm in
the two runs where joint 1 rested on the other side together with the elbow
low (`trial_2`, `replay-20261113-002953/trial_0`).

The home tolerance is not the protection against large errors: the tracking
gates are (warning at 0.15 rad; abort at 0.2 rad for 0.2 s, or at 0.3 rad),
and they are unchanged.

**Decision (2026-11-19).** What the owner had found too strict was the home
tolerance of 0.02 rad, not the rule for [home failures](#home-failures). At
the owner's request, on the reviewer's recommendation, a new series, the
third (`learning-fel-20261119-220423`), is declared in its notes before its
first run with `[home] tolerance_rad = 0.03`. `strict = true` and
`correction_retries = 5` stay; it is the only key of `follow.toml` that
differs from the second series, and the tightened tracking gates are kept.
This is a widening of the home tolerance, from 0.02 to 0.03 rad, recorded as
such, as the change from 0.01 to 0.02 rad was
([purpose and scope](#purpose-and-scope)). The rule for home failures is
unchanged and in force for the third series. H2 runs in this series
([stage H2](#stage-h2-feedback-error-learning-and-the-transfer-check)); the
second series is closed.

### H2 of the third series

`learning-fel-20261119-220423`, 2026-12-11 18:03 to 18:17, operator: the
owner; binaries and procedure at the reviewed commit `5ed2ea7` (683/683
tests on that build); the arm's bus at 4 Mbps;
`[home] tolerance_rad = 0.03`; `learn-fel.toml` as in
[stage H2](#stage-h2-feedback-error-learning-and-the-transfer-check) (least
squares, gain 0.5, regressor smoothing 0.25 s; six regressors per joint,
`g`, `tau_dyn`, `ddq`, `dq`, `coulomb` and `constant`), five updates. The
opening steps were done once (opening 1). Eight runs, each `success` at the
first attempt: `zero_1` and `zero_2` (the optional zero-offset runs), trial
0 (zero offset) and trials 1 to 5; no void attempt. Every bundle records the
commit `5ed2ea7` with `git_dirty = false`, and every `trial_K` bundle the
SHA-256 of `offset_K.csv`; the offsets and weights of updates 1 to 5
regenerate byte-identically from the logs (the reviewer's offline check).
From trial 1 on the owner ran the series alone, and the console lines of the
eight runs were not recorded
([the stop rules](#the-stop-rules-in-the-third-series), below).

| Run | Worst home error [mrad] | Worst tracking error [mrad] | Aggregate RMS [mrad] | Above 3 Hz [mrad] | Elbow RMS [mrad] |
|---|---|---|---|---|---|
| `zero_1` | 10.7 | 99.8 | 19.027 | 0.749 | 46.39 |
| `zero_2` | 12.3 | 102.1 | 19.312 | 0.765 | 47.25 |
| `trial_0` | 10.7 | 100.6 | 19.311 | 0.748 | 47.09 |

`repeat` over these three runs (`h0_repeat.json`): repeatable error
19.211 mrad (19.208 mrad debiased), non-repeatable 0.604 mrad (3.1 % of the
debiased), initial-state spread 6.136 mrad (the elbow). The H0 of
2026-11-12 measured a non-repeatable 0.750 mrad. As stage H2 step 1 says,
these runs do not reopen the H0 gate. In all eight runs: 2 missed cycles,
both in `home_correction` (one per home-error measurement), none in
`offset_ramp`, tracking or the first 200 hold rows (from `anatomy`).

Trial 0 is the third zero-offset run; trial K ran `offset_K.csv`, computed
by update K from trial K - 1 (the update also writes `weights_K.toml`).
Trial 1 ran at 18:12 and trial 5 at 18:17. The last two columns are those of
the offset the trial ran.

| Trial | Worst home error [mrad] | Worst tracking error [mrad] | Aggregate RMS [mrad] | Above 3 Hz [mrad] | Elbow RMS [mrad] | Largest offset [mrad] | Largest offset rate [rad/s] |
|---|---|---|---|---|---|---|---|
| 0 | 10.7 | 100.6 | 19.311 | 0.748 | 47.09 | 0 | 0 |
| 1 | 10.7 | 63.2 | 10.577 | 0.815 | 25.54 | 47.4 | 0.149 |
| 2 | 12.3 | 44.7 | 6.495 | 0.750 | 14.96 | 70.8 | 0.272 |
| 3 | 13.8 | 37.0 | 4.857 | 0.758 | 10.59 | 82.8 | 0.363 |
| 4 | 13.8 | 36.3 | 4.137 | 0.752 | 8.44 | 89.9 | 0.429 |
| 5 | 16.9 | 36.3 | 3.838 | 0.731 | 7.37 | 94.4 | 0.474 |

The aggregate RMS fell at every trial, by 8.734, 4.082, 1.639, 0.719 and
0.299 mrad; `RMS_5 / RMS_0` = 0.199. The error above 3 Hz did not fall
(0.748 mrad in trial 0, 0.815 in trial 1, 0.731 in trial 5).

- **Per joint**, RMS of joints 0 to 7 in trial 0: 12.40, 19.48, 7.24, 47.09,
  5.29, 12.17, 1.32, 1.80 mrad; in trial 5: 3.03, 3.78, 2.49, 7.37, 2.73,
  4.71, 0.80, 1.87 mrad; the ratio of trial 5 to trial 0: 0.24, 0.19, 0.34,
  0.16, 0.52, 0.39, 0.61, 1.04. The elbow (joint 3) carries the largest
  error throughout and has the smallest ratio; its largest error fell from
  96.9 to 26.3 mrad. The gripper (joint 7) has no motion in the reference
  and is not learned.
- **The offsets and weights.** The largest value and the largest rate of
  every offset are the elbow's, the rate at t = 10.26 s of the tracking
  (9.79 s in offset 1), at the elbow's velocity reversal. The follower's own
  limits are 0.15 rad and 0.5 rad/s. The largest rate comes almost entirely
  from the `coulomb` term: in offset 5, at the step of the largest rate, the
  terms give `coulomb` -0.435, `dq` -0.040, `ddq` +0.022, `tau_dyn` -0.020
  and `g` -0.002 of the total -0.474 rad/s. Over updates 1 to 5 the elbow's
  `coulomb` weight grew as 6.5, 13.0, 18.0, 21.8 and 24.3 mrad, and its
  `tau_dyn` weight as 0.184, 0.261, 0.403, 0.481 and 0.540 rad/Nm; neither
  had settled at update 5. Of the elbow's offset 5 (48.9 mrad RMS), the `g`
  term carries 38.4 mrad RMS, the `coulomb` term 20.5 and the `tau_dyn`
  term 3.7. The reviewer's first reading attributed the growing rate to the
  `tau_dyn` weight; the term-by-term split made for the report page (which
  reproduces the offset files to 3e-17 rad) corrected it.
- **The home sequences.** Every run applied one home correction (on the
  elbow, the clamped 50 mrad) and passed at the first check after it. The
  elbow then rested 7.7, 9.2, 12.3, 13.8, 15.3 and 16.9 mrad low over
  trials 0 to 5, more at every trial, and 10.7 and 12.3 mrad low in
  `zero_1` and `zero_2`, inside the 30 mrad tolerance. These are read from
  the last `home_correction` row, as in
  [the home sequence](#the-home-sequence-and-the-third-series-tolerance);
  the reading flickers by one encoder step (1.5 mrad), and trial 4's elbow
  was measured at 13.8 mrad at its home check. Joint 1 rested 7.7 to
  10.7 mrad high in trials 0 to 4 and 13.8 mrad low in trial 5; it gives the
  worst home error of trials 0 and 1.
- **Servo parameters.** `params_1_first.toml` (after `zero_1`) and
  `params_1_after.toml` (after trial 5) are byte-identical: the recorded
  fields are equal. `params_1_before.toml`, taken at the opening, differs
  from them only in `operating_mode` (0 against 3, on all eight servos), the
  difference declared in the series' notes before the first run and
  described in part (b) of the rule after
  [opening step 6](#opening-steps-at-power-on-and-after-any-issue). All
  three read `baud_rate = 6`; apart from it, the recorded fields of the
  first and after dumps equal those of the second series' dumps.
- **The simulated series** of the same configuration (the series' `sim/`),
  *simulation, quoted for comparison only and never as hardware evidence*:
  24.236, 12.605, 7.207, 5.024, 4.314 and 4.110 mrad, offset rates 0.081 to
  0.170 rad/s. On the arm trial 0 and trial 5 were both lower than in the
  simulation, and the offset's rate was higher at every update.

**Predictions against measurements.** The predictions of 2026-11-19 were
made from one log, the second series' `trial_0/hardware.csv` (*offline
predictions, not results*; see
[stage H2](#stage-h2-feedback-error-learning-and-the-transfer-check)):

| | Predicted | Measured |
|---|---|---|
| Trial 0 aggregate RMS | near 20 mrad | 19.311 mrad |
| Trial 1 aggregate RMS | near 11 mrad | 10.577 mrad |
| Settled aggregate RMS | near 4 mrad | 3.838 mrad in trial 5, 0.299 mrad below trial 4 |
| First offset | at most 51 mrad, 0.162 rad/s | 47.4 mrad, 0.149 rad/s |
| Converged offset | at most 102 mrad, 0.324 rad/s | at update 5: 94.4 mrad, 0.474 rad/s, still rising |

The error predictions held. The rate prediction did not: the offset's rate
passed 0.324 rad/s at update 3 (0.363 rad/s) and reached 0.474 rad/s at
update 5, still rising with the elbow's `coulomb` weight, whose term carries
the largest rate at the elbow's velocity reversal.

**Against H1** (the ILC series of 2026-11-12): feedback-error learning took
the aggregate RMS from 19.311 to 3.838 mrad in five updates (ratio 0.199),
ILC from 20.340 to 2.094 mrad (ratio 0.103). The two ran 29 days apart,
with home tolerances of 0.03 and 0.02 rad and the bus at 4 and 3 Mbps, on
the same reference and otherwise the same follow configuration; each is one
series. A report page of the experiment, with a comparison with ILC, was
made on 2026-12-11, and its files are in the series' `report/` (derived, not
listed in the manifest); it gives the hand (TCP) position error by the
model's forward kinematics (*computed, not measured at the hand*), RMS over
trials 0 to 5: 22.80, 11.96, 6.80, 4.71, 3.70 and 3.49 mm (ILC series:
23.88, 11.66, 6.71, 3.97, 2.62 and 1.91 mm).

**Limits.** One reference, one sitting, one arm, five updates. The error
above 3 Hz did not fall. The transfer of the weights to another motion was
not tested. The offsets are valid only for this reference, rate and mode.

**Closure.** "The sitting is over" (the owner, 2026-12-11): the third series
is closed, and nothing further runs in it.

#### The stop rules in the third series

After the sitting, on 2026-12-11, the owner decided: "Ignore the stop
rules." The stop rules and the success statement declared for H2
([H2's numbers](#stage-h2-feedback-error-learning-and-the-transfer-check))
are set aside by the owner for this series, and they are not evaluated in
its results. The facts those rules were about:

- The offset of trial 5, `offset_5.csv`, has a maximum rate of 0.474 rad/s
  (the elbow), above the 0.45 rad/s declared for S6 and below the
  follower's own limit of 0.5 rad/s. Trial 5 was run with it.
- The final holds of trials 1, 3 and 4 were ended by the operator's Enter
  after 1.89, 1.72 and 1.92 s; the page asks for 2 s
  ([conducting one run](#conducting-one-run)). The updates that read these
  logs (updates 2, 4 and 5) report `tail_samples` 189, 172 and 192.
  Recomputing updates with the hold cut that short (updates 1 and 3, with
  172 and with 189 hold rows; the reviewer's offline check) gives the same
  weights and offset values: the FEL weights are fitted on the tracking
  rows. The other five holds lasted 2.00 to 7.33 s.
- From trial 1 on the owner ran the series alone. The console lines of the
  eight runs (the result line, the `hardware timing:` and `hardware faults:`
  lines, any `warning:` line, the exit status) were not recorded, so those
  rest on the bundles' `status` alone, `success` in all eight.

## Records

Kept for every trial: the bundle (recommended: `--bundle` binds the inputs,
the offset as `offset.csv`, the log as `hardware.csv`, `result.toml` with
`offset_method`, `offset_trial` and `offset_sha256`, and a SHA-256 manifest
with the commit), plus outside it the offset file the update wrote, the update
report and the `anatomy` JSON. Without `--bundle`, keep at least the log, the
offset, the report and the follow configuration. Kept for the series:
`follow.toml`, the learn configurations, `h0_repeat.json`,
the servo parameter dumps of every opening, the simulated series directory,
the commit hash and its test result, and the sitting notes (date, operator,
console lines and exit statuses, observations, temperatures, every stop and
the rule that caused it).

Raw logs are never committed: the series directory is outside the repository.
After a sitting, the owner copies the whole series directory into the private
archive, and a section is added to the [data archive manifest](../records/data-archive.md)
following its conventions: one section per archived directory with its
archival date, one row per file with its role and SHA-256, and bundles listed
by their `manifest.toml`, as the existing follow sections do. Every hardware
bundle holds a file named `hardware.csv`, so records cite a run by its
directory-qualified name (for example `trial_3/hardware.csv`). The archive's
location is never written into a tracked file. The two series of 2026-11-12
are listed there
([first series](../records/data-archive.md#learning-ilc-20261112-224931-learning-trials-first-series-2026-11-12),
[second series](../records/data-archive.md#learning-ilc-20261112-234148-learning-trials-second-series-h0-and-h1-2026-11-12)).
The second series is closed, and its `notes.txt` is listed there too. Its
`fel/` (the preparation of H2) and `home_tolerance_20261119/` (the analysis
of [the home sequence](#the-home-sequence-and-the-third-series-tolerance))
are derived, hold no hardware telemetry, and are not listed. The third
series, `learning-fel-20261119-220423`, is closed ("The sitting is over",
the owner, 2026-12-11) and is listed there too
([third series](../records/data-archive.md#learning-fel-20261119-220423-learning-trials-third-series-h2-2026-12-11));
its sitting notes (`notes.txt`) are listed there too. Its `sim/` (the
simulated series) and `report/` (the report page of the experiment) are
derived, hold no hardware telemetry, and are not listed.

The learning curve reported is `RMS_0` to `RMS_5` (from the update reports and
`anatomy`), together with the H0 `repeat` result and each trial's `anatomy`
(per joint, and above 3 Hz). The theory note and the
[overview's evidence table](../guide/overview.md) are updated only from these
archived records; a simulation result is never quoted as hardware evidence.

## Open decisions for the owner

What is still open (2026-12-11):

- The H2 transfer check (the weights of feedback-error learning on a second
  taught reference), and what result of it counts. The check was not part of
  the H2 sitting of 2026-12-11.
- The number of trials per sitting, and whether a series may span days.
  H2 no longer makes the second series span days, since it runs in a series
  of its own; the question would arise again if the transfer check, which
  is not part of the H2 sitting, were run in the third series on a later
  day. *As run (noted 2026-12-11):* the closure of the third series rules
  that out; a transfer check would run as a new series of its own
  ([stage H2](#stage-h2-feedback-error-learning-and-the-transfer-check),
  step 3). The offset is bound to the reference, its processing, the rate and
  the mode, not to the day; servo temperature is not controlled, and the
  servo gains are checked only through the parameter dumps.

Settled since the decisions of 2026-11-12:

- The numbers of H1 (S4 to S7 and the success criterion): fixed after H0
  and approved by the owner "for now" on 2026-11-12
  ([the H1 numbers as fixed](#the-h1-numbers-as-fixed)).
- The per-joint part of S5, which could trigger on noise alone on a joint
  with almost no error above 3 Hz in trial 0: settled by the 1.0 mrad floor
  in the fixed S5 (same table).
- The numbers of H2: proposed by the study's reviewer and confirmed by the
  owner on 2026-11-19
  ([stage H2](#stage-h2-feedback-error-learning-and-the-transfer-check)); a
  triggered S4, S5 or S6 is handled as
  [a triggered S4, S5 or S6 in H2](#a-triggered-s4-s5-or-s6-in-h2) sets.
- The home question (2026-11-19): what the owner found too strict was the
  home tolerance, not the rule for [home failures](#home-failures), which
  stays unchanged. H2 runs in a third series, declared with
  `[home] tolerance_rad = 0.03`, a widening
  ([the home sequence and the third series' tolerance](#the-home-sequence-and-the-third-series-tolerance)).
- The learn settings of H2: kept after the rough search of 2026-11-19
  ([stage H2](#stage-h2-feedback-error-learning-and-the-transfer-check)).
- The stop rules of H2 (2026-12-11, after the sitting): "Ignore the stop
  rules." The owner set them and the success statement aside for the third
  series ([the stop rules in the third series](#the-stop-rules-in-the-third-series)).
- The third series (2026-12-11): "The sitting is over." The series is
  closed, and nothing further runs in it
  ([H2 of the third series](#h2-of-the-third-series)).
