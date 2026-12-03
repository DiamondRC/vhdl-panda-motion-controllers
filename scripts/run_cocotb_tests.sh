#!/usr/bin/env bash
# ------------------------------------------------------------------------------
#  File:   run_cocotb_tests.sh
#  Desc:   Run every cocotb test with GHDL.
#  Author: richard.cunningham@diamond.ac.uk
# ------------------------------------------------------------------------------
#
# 
# ------------------------------------------------------------------------------
# Usage: [PANDA_BOARD=panda1|panda2] scripts/run_cocotb_tests.sh [pytest args]
#
# Needs GHDL (GCC or LLVM back end, for VPI) and cocotb >= 2 in the active
# Python environment. Builds for PANDA_BOARD (default panda1); builds land in
# build/cocotb/<board>/.
# ------------------------------------------------------------------------------

set -u

ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT" || exit 1

exec python -m pytest -v "$ROOT/tb" "$@"
