---
name: preflight
description: Run the repo's validation gauntlet — build, the ctest suites (the six `slow` 1 kHz tests only when the change calls for them or before a merge), strict mkdocs, ruff over tools/. Use before any commit or when asked to verify the working tree.
---

Run these from the repo root, in order, stopping to report on the first
failure. If `build/` does not exist, configure first with
`cmake -B build -DCMAKE_BUILD_TYPE=Release`.

1. `cmake --build build -j`
2. `ctest --test-dir build --output-on-failure`
3. `uv run mkdocs build --strict`
4. `uvx ruff check tools/`

Step 2 skips the six tests labelled `slow` (the long `x7_pd` runs,
`x7_float_reply_smoke` and `x7_float_1khz_example_smoke` on the
reply-paced 1 kHz loop, about 26 minutes, each alone) and lists them as
"Skipped". Run them too, with

    RTCTRL_SLOW_TESTS=1 ctest --test-dir build --output-on-failure

(or only them: add `-L slow`) when

- the change touches the PD or the float app or their support code
  (`apps/gravity/`), the `x7_float_1khz` example,
  `arm::JointPd`, the reply-paced loop (`arm::ReplyPacedArm`, the runner),
  the session code they start with, the hardware or `dxl` layer, the
  emulator, or `tests/integration/check_float_log.py` and the PD tools;
- before a merge to `main`;
- before an operator build for a hardware sitting.

Never run them while anything else loads the machine: they keep the
loop's 1 kHz limits.

Report one line per step (pass/fail, with counts — e.g. "132/132 tests"),
and say whether the slow tests ran or were skipped.
All four must pass before a commit; do not skip the docs or ruff steps for
"code-only" changes — doc snippets and the Python analysis tooling are
review-audited too.
