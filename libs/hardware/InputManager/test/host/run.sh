#!/bin/sh
# Builds and runs gesture math, raw button and async polling tests.
set -e
cd "$(dirname "$0")"
BUILD_DIR="${TMPDIR:-/tmp}/freeink-input-tests"
mkdir -p "$BUILD_DIR"
c++ -std=c++17 -Wall -Wextra -Werror test_multitouch_gesture_math.cpp -o "$BUILD_DIR/test_multitouch_gesture_math"
"$BUILD_DIR/test_multitouch_gesture_math"
c++ -std=c++17 -Wall -Wextra -Werror -Wno-unused-parameter \
  -DFREEINK_DEVICE_ONEPAGE=1 -DFREEINK_CAP_TOUCH=0 \
  -Imetalio_stubs -I../../include -I../../../BoardConfig/include \
  test_onepage_buttons.cpp ../../src/InputManager.cpp -o "$BUILD_DIR/test_onepage_buttons"
"$BUILD_DIR/test_onepage_buttons"
c++ -std=c++17 -Wall -Wextra -Werror -Wno-unused-parameter -pthread -fsanitize=address,undefined \
  -DFREEINK_DEVICE_X4=1 \
  -Iasync_stubs -Imetalio_stubs -I../../include -I../../../BoardConfig/include \
  test_async_poll.cpp ../../src/InputManager.cpp -o "$BUILD_DIR/test_async_poll"
"$BUILD_DIR/test_async_poll"
