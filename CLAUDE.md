# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

rtctrl — C++17 control library for the CRANE-X7 7-DOF arm (mi-lib dynamics, DynamixelSDK bus).

## Build, test, docs

- First build: `git submodule update --init`, then `./tools/bootstrap_milib.sh`
  (drives the `third_party/mi-lib` metapackage: clones the member libraries, pins
  them via the tracked `tools/milib_versions.lock`, installs to the prefix in its
  `config.local` —
  seeded to `.local/`; the generated and auto-allowed `.envrc` provides
  PATH/LD_LIBRARY_PATH via direnv), then
  `cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j`.
- Tests: `ctest --test-dir build --output-on-failure` (labels `unit` and
  `integration`; integration is headless — pty emulator + roki sim). Tests run
  with the repo root as working directory (they load `models/` and `config/` by
  relative path). The six tests that run a program end to end at the 1 kHz
  loop's limits (the four long `x7_pd` tests, `x7_float_reply_smoke` and
  `x7_float_1khz_example_smoke`) carry the label `slow` and are skipped (and
  listed as skipped) unless `RTCTRL_SLOW_TESTS=1` is set; CI does not set it.
  The full suite is `RTCTRL_SLOW_TESTS=1 ctest --test-dir build`.
- Docs: `uv run mkdocs build --strict` from the repo root. There are TWO
  separate uv projects: the root pyproject is docs-only; analysis tooling runs
  as `uv run --project tools tools/ident_analysis.py …`.
- Python lint: `uvx ruff check tools/` must stay clean (a standing review criterion).

## Gotchas

- Link only the plain C mi-lib libraries — the `_cpp` variants miscompile the
  roki-fd/zm ODE path (heap corruption). C++-only static members are defined in
  `src/milib_cpp_compat.cpp`; `cmake/FindMiLib.cmake` already handles this — do
  not "fix" it.
- Dynamixel layer: operating-mode writes require torque off; the servo Bus
  Watchdog counts reads as traffic too; `deactivate()` is NOT an e-stop.

## Conventions

- Conventional Commits; a commit is a module plus its tests. Small standalone
  work goes straight to `main` and is pushed. A multi-step feature lives on its
  own branch from the start (the near-1 kHz control work: `feature/near-1khz`)
  and merges to `main` when a step is complete.
- Canonical 8-DOF joint order everywhere above the `dxl` layer; SI units (rad,
  Nm, A, V) outside `dxl/conversions.hpp` — raw servo units never leak upward
  (deliberate exceptions: operating-mode codes and the raw profile-register
  passthroughs on `CraneX7`).
- Testing ladder (the project's core rule): pure logic → Catch2 unit test in
  `tests/unit/`; anything touching the bus → `emu::FakePacketIO`, new wire
  behavior → the pty fixture in `tests/integration/`; anything producing motion
  → `SimArm` acceptance first, hardware only after. A sim pass is necessary,
  never sufficient.
- The owner's external reviewer is consulted at agreed gates, not per commit:
  before the first torque-on with a new control loop, and before widening
  powered motion beyond the wrist. Remind the owner when a gate is near.
  A reviewer finding marked as a blocker (it names a concrete failure scenario)
  is fixed before power-on; other findings are weighed with the owner, who
  decides. The powered go stays with the owner.
- Never widen tolerances, gates, or timeouts as a remedy for a failing check.
  A new operating regime (such as the 1 kHz loop) gets its own limits, agreed
  with the owner before the first run.
- Scale validation to the change: affected tests while working, the full suite
  (with `RTCTRL_SLOW_TESTS=1`) once before a merge and before an operator
  build. The `slow` tests also run when a change touches the PD app, the
  float app, the `x7_float_1khz` example or the session code it starts with,
  `JointPd`, the reply-paced loop, the hardware or `dxl` layer, the emulator or
  the log checker. No sealed packets, host freezes, or tracing unless a
  specific failure needs diagnosis.
- Docs prose avoids em dashes: use a colon (explanation/consequence), semicolon
  (independent clauses), comma (light aside), or parentheses (interruptions)
  by clause role. Exempt: fenced code/mermaid content, the overview evidence
  table's verdict cells, and everything under `docs/records/` (the archival
  pages keep their punctuation as originally recorded).

## Data and hardware

- Raw hardware telemetry (root-level `*.csv` etc.) is NEVER committed
  (gitignored). It belongs in the operator's private archive per
  `docs/records/data-archive.md` (manifest row with SHA-256; only the `.dwells.json`
  sidecars are tracked, under `data/`). Never write the archive's location into
  any tracked file.
- The 0.6 excursion-scale cap in `x7_track` is FINAL (closure 2026-07-28; see
  `docs/records/history.md`, the computed-torque and identification chapters). Do not
  propose lifting it.
- Hardware sessions follow `docs/hardware/bringup.md` (power cutoff within
  reach, first motion = wrist only); use a unique `--log` filename per attempt.
