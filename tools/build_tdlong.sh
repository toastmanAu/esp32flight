#!/bin/sh
# Build the LilyGO T-Display-S3-Long (640x180) variant into build-tdlong/.
# Keeps its sdkconfig inside the build dir so it never fights the default
# variant over the project-root sdkconfig. Extra arguments go to idf.py,
# e.g. tools/build_tdlong.sh -p /dev/ttyACM0 flash monitor
set -e
cd "$(dirname "$0")/.."
[ -f build-tdlong/sdkconfig ] || set -- set-target esp32s3 build "$@"
[ $# -gt 0 ] || set -- build
exec idf.py -B build-tdlong \
       -DSDKCONFIG=build-tdlong/sdkconfig \
       -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.board.tdlong" "$@"
