#!/usr/bin/env sh
# Build and run the control-algorithm and EKF host tests (any C11 compiler with libm; default gcc).
# Usage, from anywhere:  sh "Control Algorithm/tests/run_tests.sh"
set -e
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
CC="${CC:-gcc}"
OUT="${TMPDIR:-/tmp}/atlas_fin_control_tests"
"$CC" -std=c11 -O1 -Wall -Wextra -Werror \
    -I"$ROOT/Control Algorithm" -I"$ROOT/State Estimation" -I"$ROOT/Control Algorithm/tests" \
    "$ROOT/Control Algorithm/tests/test_fin_control.c" \
    "$ROOT/Control Algorithm/tests/test_ekf.c" \
    "$ROOT/Control Algorithm/tests/sim_rocket.c" \
    "$ROOT/Control Algorithm/atlas_fin_control.c" \
    "$ROOT/Control Algorithm/atlas_attitude_controller.c" \
    "$ROOT/State Estimation/atlas_ekf.c" \
    -lm -o "$OUT"
"$OUT"
