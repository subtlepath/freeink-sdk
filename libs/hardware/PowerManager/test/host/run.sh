#!/bin/sh
# Compiles PowerManager and the real Xteink board profiles against a model of the
# pads (stubs/pads.h) and checks the opt-in sleep holds: the X4's battery latch
# and its powered card's CS held HIGH through deep sleep, and released on wake
# without a dip; no hold on the X3, X4 Pro or X4 Classic card.
set -eu
cd "$(dirname "$0")"
BUILD_DIR=$(mktemp -d "${TMPDIR:-/tmp}/freeink-power.XXXXXX")
trap 'rm -rf "$BUILD_DIR"' EXIT
for devices in "-DFREEINK_DEVICE_X3=1 -DFREEINK_DEVICE_X4=1" "-DFREEINK_DEVICE_X4PRO=1 -DFREEINK_DEVICE_X4CLASSIC=1"; do
  # shellcheck disable=SC2086
  c++ -std=c++17 -Wall -Wextra -Werror ${CXXFLAGS:-} $devices \
    -Istubs -I../../include -I../../../BoardConfig/include \
    test_sleep_holds.cpp ../../src/PowerManager.cpp -o "$BUILD_DIR/test_sleep_holds"
  "$BUILD_DIR/test_sleep_holds"
done
