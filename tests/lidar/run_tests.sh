#!/bin/bash
# Host tests of the RPLIDAR module: builds tests/lidar/test_rplidar.c against
# the real driver, protocol and simulator sources, for several ways of
# mounting the lidar, and runs them. Prints PASS for each and ALL OK at the end.
#
#   tests/lidar/run_tests.sh
set -e -o pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
HOME_PPRZ="$(cd "$HERE/../.." && pwd)"
SRC="$HOME_PPRZ/sw/airborne"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

export RPLIDAR_SIM_WORLD="$HERE/test_world.xml"
FLAGS="-std=gnu99 -O2 -Wall -Wextra -Werror -DSITL=1 -DPERIODIC_TELEMETRY=0"
INC="-I$HERE/stubs -I$SRC $(pkg-config --cflags glib-2.0 libxml-2.0)"
LIBS="$(pkg-config --libs glib-2.0 libxml-2.0) -lm"

fail=0
for cfg in "0 FALSE" "90 FALSE" "-135 FALSE" "0 TRUE" "45 TRUE"; do
  set -- $cfg
  exe="$OUT/test_rplidar_$RANDOM"
  gcc $FLAGS -DRPLIDAR_MOUNT_ANGLE="$1.f" -DRPLIDAR_MIRROR="$2" $INC \
      "$HERE/test_rplidar.c" "$SRC/modules/lidar/rplidar.c" \
      "$SRC/modules/lidar/rplidar_protocol.c" "$SRC/modules/lidar/rplidar_sim.c" \
      $LIBS -o "$exe"
  "$exe" | grep -v '^RPLIDAR sim:' || fail=1
done

if [ $fail -eq 0 ]; then echo "ALL OK"; else echo "SOME TESTS FAILED"; exit 1; fi
