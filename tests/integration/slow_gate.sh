#!/usr/bin/env bash
# The gate of the tests labelled `slow` (tests/CMakeLists.txt): each of them
# keeps the 1 kHz limits of the reply-paced loop, so it runs alone
# (RUN_SERIAL) on a machine nothing else loads (a shared CI runner is not
# one), and together they take most of the suite's time. A plain ctest run
# therefore skips them, and says so; they run on request:
#
#   RTCTRL_SLOW_TESTS=1 ctest --test-dir build            # everything
#   RTCTRL_SLOW_TESTS=1 ctest --test-dir build -L slow    # only these
#
# Nothing inside a test changes with the gate: no limit, timeout or run.
# Usage: slow_gate.sh COMMAND [ARG...]
if [ "${RTCTRL_SLOW_TESTS:-0}" != "1" ]; then
  echo "SLOW TEST SKIPPED: set RTCTRL_SLOW_TESTS=1 to run it"
  exit 0
fi
exec "$@"
