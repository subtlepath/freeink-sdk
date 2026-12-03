#!/bin/sh
# The parts of the emulator that can be checked without a firmware image.
set -eu
SIM_DIR=$(cd "$(dirname "$0")/.." && pwd)
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT

run() {  # name, then the sources and libraries it needs
  name=$1
  shift
  "${CXX:-c++}" -std=c++17 -O1 -Wall -Wextra "$SIM_DIR/test/$name.cpp" "$@" -o "$OUT/$name"
  "$OUT/$name"
}

E=$SIM_DIR/emu
run sha
run inflate -lz
run flash "$E/FlashController.cpp" "$E/Peripherals.cpp" "$E/Bus.cpp" "$E/Image.cpp" "$E/Soc.cpp" "$E/Md5.cpp"
run psram "$E/Bus.cpp" "$E/Soc.cpp" "$E/Image.cpp" "$E/Md5.cpp"
run xtensa "$E/XtensaCore.cpp" "$E/Bus.cpp" "$E/Soc.cpp" "$E/Image.cpp" "$E/Md5.cpp" \
  "$E/Rom.cpp" "$E/RomHandlers.cpp" "$E/RomFlash.cpp"
