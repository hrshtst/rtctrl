# rtctrl documentation

Control library for the CRANE-X7 7-DOF arm: robust IK, dynamics-based
control, a sim⇄real bridge, and a fully emulated test path down to the
wire protocol.

## Guide

1. [Overview & philosophy](guide/overview.md): what this is and the
   principles behind it
2. [Getting started](guide/getting-started.md): build, test, and the
   five-minute no-robot tour
3. [Architecture](guide/architecture.md): layers, canonical
   coordinates, the bridge, safety
4. [Usage](guide/usage.md): the library as an API, with code
5. [Writing your own 1 kHz controller](guide/own-1khz-controller.md):
   a current-mode program of your own on the reply-paced loop

## Theory

- [Dynamics foundations](theory/dynamics-foundations.md): equations of
  motion, the 8↔9 coordinate spaces, virtual-work force mapping,
  torque↔current
- [Gravity compensation](theory/gravity-compensation.md): the floating
  arm: law, stability, verification
- [Computed-torque control](theory/computed-torque.md):
  inverse-dynamics feedforward tracking: law, error dynamics,
  trajectories, results, and what the hardware taught us
- [Flexible-mode identification](theory/identification.md): the
  mathematics of the closed campaign: why delayed damping pumps the
  4–5 Hz mode, the stepped-sine/least-squares method, observability
  limits, and the experimentally scoped null result

## Hardware

- [Bring-up checklist](hardware/bringup.md): the ordered physical
  procedure, safety rules, watchdog drill, troubleshooting
- [Near-1 kHz control](hardware/near-1khz.md): the reply-paced
  current-mode loop at 1 kHz, its prerequisites and limits, running the
  float and the joint PD on it, and the results on the arm
- [Gravity demo](hardware/gravity-demo.md): the simplified floating-arm
  demonstration with customizable torque constants; the
  experimental-calibration policy, never acceptance evidence

## Project records

- [Project history](records/history.md): the consolidated record: milestones,
  the gravity-calibration arc and its waiver, the computed-torque
  campaign and the final 0.6 cap, the closed EFL and identification
  trials, and every standing decision with its evidence
- [Data archive manifest](records/data-archive.md): every archived hardware
  dataset's role and SHA-256; bare-filename citations resolve here
- [Vendor parity](records/parity.md): `rt_manipulators_cpp` capabilities
  mapped to their rtctrl equivalents and proving tests, plus the
  consciously simplified vendor surface
