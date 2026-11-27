#!/bin/bash
# Host tests of the SLAM modules: builds tests/slam/test_icp2d.c against the
# real ICP source and runs it. Prints PASS for each and ALL OK at the end.
#
#   tests/slam/run_tests.sh
set -e -o pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
HOME_PPRZ="$(cd "$HERE/../.." && pwd)"
SRC="$HOME_PPRZ/sw/airborne"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

# -Wdouble-promotion: the ICP must stay in
# single precision, as on the Cortex-M4F FPU
FLAGS="-std=gnu99 -O2 -Wall -Wextra -Werror"
LIB_FLAGS="$FLAGS -Wdouble-promotion"

gcc $LIB_FLAGS -I"$SRC" -c "$SRC/modules/slam/icp2d.c" -o "$OUT/icp2d.o"
gcc $FLAGS -I"$SRC" "$HERE/test_icp2d.c" "$OUT/icp2d.o" -lm -o "$OUT/test_icp2d"
fail=0
"$OUT/test_icp2d" || fail=1

if [ $fail -eq 0 ]; then echo "ALL OK"; else echo "SOME TESTS FAILED"; exit 1; fi
