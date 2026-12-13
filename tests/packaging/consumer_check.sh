#!/usr/bin/env bash
# The installed rtctrl package, used from outside the repository:
#  1. cmake --install BUILD_DIR into a staging prefix, which is then moved
#     (the package must not depend on where it was installed);
#  2. the installed tree holds include/, lib/ and share/ only (no program is
#     installed), and the package files name no path of the source or the
#     build tree;
#  3. tests/packaging/consumer, copied out of the tree, configures against
#     the moved prefix alone (CMAKE_PREFIX_PATH) and finds rtctrl there,
#     builds, and its program prints "consumer OK" (it opens no port).
# BUILD_DIR must be built. The package finds mi-lib through its <lib>-config
# scripts on PATH: the check puts the directories of the scripts BUILD_DIR
# was configured with first on PATH, so the consumer gets the mi-lib the
# library was built with whatever the caller's PATH holds. The consumer
# finds mi-lib's and the installed DynamixelSDK library by its build RPATH.
# Everything is created in one fresh child of SCRATCH_DIR (mktemp -d), and
# only that child is removed. CMAKE overrides the cmake executable.
set -euo pipefail

if [ "$#" -ne 2 ]; then
  echo "usage: consumer_check.sh BUILD_DIR SCRATCH_DIR" >&2
  exit 2
fi
CMAKE=${CMAKE:-cmake}
SRC_DIR=$(cd -- "$(dirname -- "$0")/../.." && pwd -P)
BUILD_DIR=$(cd -- "$1" && pwd -P)
if [ ! -f "$BUILD_DIR/CMakeCache.txt" ]; then
  echo "not a configured build directory: $BUILD_DIR" >&2
  exit 2
fi
mkdir -p -- "$2"
SCRATCH_DIR=$(cd -- "$2" && pwd -P)

WORK=$(mktemp -d "$SCRATCH_DIR/consumer_check.XXXXXX")
case "$WORK" in
  "$SCRATCH_DIR"/consumer_check.??????) ;;
  *) echo "unexpected scratch directory: '$WORK'" >&2; exit 2 ;;
esac
trap 'rm -rf -- "${WORK:?}"' EXIT

run() {  # log name, command...
  local log="$WORK/$1.log"
  shift
  if ! "$@" >"$log" 2>&1; then
    echo "FAILED: $*"
    cat -- "$log"
    exit 1
  fi
}

# ---- 1. install, then move the prefix
STAGE="$WORK/stage"
PREFIX="$WORK/prefix"
run install "$CMAKE" --install "$BUILD_DIR" --prefix "$STAGE"
mv -- "$STAGE" "$PREFIX"

# ---- 2. the installed tree
for entry in "$PREFIX"/*; do
  case "${entry##*/}" in
    include | lib | lib64 | share) ;;
    *) echo "unexpected entry in the installed tree: ${entry##*/}"; exit 1 ;;
  esac
done
CONFIG=$(find "$PREFIX" -path '*/cmake/rtctrl/rtctrlConfig.cmake' -print -quit)
if [ -z "$CONFIG" ]; then
  echo "no rtctrlConfig.cmake was installed"
  exit 1
fi
PKG_DIR=$(dirname -- "$CONFIG")
if grep -rlF -e "$SRC_DIR" -e "$BUILD_DIR" -- "$PKG_DIR"; then
  echo "the package files above name the source or the build tree"
  exit 1
fi

# ---- 3. the consumer, out of the tree, against the prefix alone
# mi-lib as BUILD_DIR found it (the MILIB_<lib>_CONFIG cache entries).
while IFS= read -r milib_config; do
  milib_bin=$(dirname -- "$milib_config")
  case ":$PATH:" in
    *":$milib_bin:"*) ;;
    *) PATH="$milib_bin:$PATH" ;;
  esac
done < <(sed -n 's/^MILIB_[A-Za-z0-9_-]*_CONFIG:FILEPATH=//p' \
           "$BUILD_DIR/CMakeCache.txt")
export PATH
cp -R -- "$SRC_DIR/tests/packaging/consumer" "$WORK/consumer"
CONFIGURE=(-S "$WORK/consumer" -B "$WORK/consumer-build"
           -DCMAKE_BUILD_TYPE=Release "-DCMAKE_PREFIX_PATH=$PREFIX")
# The compiler the library was built with.
CXX_COMPILER=$(sed -n 's/^CMAKE_CXX_COMPILER:[A-Z]*=//p' \
                 "$BUILD_DIR/CMakeCache.txt")
if [ -n "$CXX_COMPILER" ]; then
  CONFIGURE+=("-DCMAKE_CXX_COMPILER=$CXX_COMPILER")
fi
run configure "$CMAKE" "${CONFIGURE[@]}"
if ! grep -qxF "rtctrl_DIR:PATH=$PKG_DIR" \
       "$WORK/consumer-build/CMakeCache.txt"; then
  echo "rtctrl was not found in the installed prefix:"
  grep '^rtctrl_DIR' "$WORK/consumer-build/CMakeCache.txt" || true
  exit 1
fi
run build "$CMAKE" --build "$WORK/consumer-build"

if ! OUT=$("$WORK/consumer-build/rtctrl_consumer" 2>&1); then
  echo "the consumer failed: $OUT"
  exit 1
fi
if [ "$OUT" != "consumer OK" ]; then
  echo "unexpected consumer output: $OUT"
  exit 1
fi
echo "packaging consumer check OK"
