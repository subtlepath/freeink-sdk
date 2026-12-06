#!/bin/sh
# Compiles RecoveryBoot against a model of the flash, the card and the keys (stubs/) and checks that
# the slot-only hatch (checkSlotCombo) only ever selects slot 0: no card, no file, no app writes.
set -eu
cd "$(dirname "$0")"
BUILD_DIR=$(mktemp -d "${TMPDIR:-/tmp}/freeink-recovery.XXXXXX")
trap 'rm -rf "$BUILD_DIR"' EXIT
# shellcheck disable=SC2086
c++ -std=c++17 -Wall -Wextra -Werror ${CXXFLAGS:-} -Istubs -I../../include \
  test_slot_combo.cpp ../../src/RecoveryBoot.cpp -o "$BUILD_DIR/test_slot_combo"
"$BUILD_DIR/test_slot_combo"
