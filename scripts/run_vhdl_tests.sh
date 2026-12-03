#!/usr/bin/env bash
# ------------------------------------------------------------------------------
#  File:   run_vhdl_tests.sh
#  Desc:   Build and run every self-checking VHDL testbench with GHDL.
#  Author: richard.cunningham@diamond.ac.uk
# ------------------------------------------------------------------------------
#
#
# ------------------------------------------------------------------------------
# Usage: [PANDA_BOARD=panda1|panda2] scripts/run_vhdl_tests.sh [testbench ...]
#
# Builds for PANDA_BOARD (default panda1): its src/boards/<board> sources and
# no other board's. Analyses the simulation-only unisim models into library
# 'unisim',
# imports the sources and testbenches into 'work', 
# then elaborates and runs each testbench entity from the repository root,
# so fixture paths in testbenches are relative to it.
#
# Exits non-zero if any testbench fails.
# ------------------------------------------------------------------------------

set -u

ROOT=$(cd "$(dirname "$0")/.." && pwd)
BOARD=${PANDA_BOARD:-panda1}
BUILD=${BUILD_DIR:-$ROOT/build/ghdl/$BOARD}
STOP_TIME=${STOP_TIME:-200ms}
GHDL_FLAGS=(--std=08 -frelaxed)

if [ ! -d "$ROOT/src/boards/$BOARD" ]; then
    echo "No board $BOARD in $ROOT/src/boards" >&2
    exit 1
fi

mkdir -p "$BUILD"
cd "$BUILD" || exit 1
rm -f work-obj08.cf unisim-obj08.cf

ghdl -a "${GHDL_FLAGS[@]}" --work=unisim \
    "$ROOT/tb/sim_models/unisim/vcomponents.vhd" \
    "$ROOT/tb/sim_models/unisim/dsp48e1.vhd" \
    "$ROOT/tb/sim_models/unisim/dsp48e2.vhd" || exit 1

mapfile -t SOURCES < <(
    find "$ROOT/src" "$ROOT/tb" -name '*.vhd' \
        -not -path '*/pids/*' -not -path '*/sim_models/*' \
        -not -path '*/boards/*' | sort
    find "$ROOT/src/boards/$BOARD" -name '*.vhd' | sort
)
ghdl -i "${GHDL_FLAGS[@]}" "${SOURCES[@]}" > import.log 2>&1 || {
    cat import.log
    exit 1
}

if [ "$#" -gt 0 ]; then
    BENCHES=("$@")
else
    mapfile -t BENCHES < <(
        # accidently called some tbs 'tds' - this catches that!
        grep -hoiE '^\s*entity\s+\w+_td\s+is' "$ROOT/tb" -r \
            --include='*.vhd' --exclude-dir=pids |
            awk '{print tolower($2)}' | sort -u
    )
fi

failed=0
for tb in "${BENCHES[@]}"; do
    printf '%-32s ' "$tb"
    if ! ghdl -m "${GHDL_FLAGS[@]}" "$tb" > "$tb.make.log" 2>&1; then
        echo "BUILD FAILED (see $BUILD/$tb.make.log)"
        failed=1
        continue
    fi
    # Run from the repository root so testbench fixture paths are relative
    # to it.
    (cd "$ROOT" && "$BUILD/$tb" --ieee-asserts=disable \
        --stop-time="$STOP_TIME") > "$tb.run.log" 2>&1
    rc=$?
    if [ "$rc" -eq 0 ] && grep -qE 'TESTS PASS|PASSED' "$tb.run.log"; then
        echo "pass"
    else
        echo "FAIL (see $BUILD/$tb.run.log)"
        failed=1
    fi
done

exit "$failed"
