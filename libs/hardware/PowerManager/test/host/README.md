# Power manager host tests

Run `sh libs/hardware/PowerManager/test/host/run.sh` from the SDK root.

Compiles the production `PowerManager.cpp` and the real `BoardConfig.h` Xteink
profiles (an X3+X4 build and an X4 Pro+X4 Classic build) against a model of the
pads (`stubs/pads.h`): each pad shows its output register while it is an
output, floats as an input, and freezes while held. A deep-sleep wake resets
the registers and keeps the holds, which live in the RTC domain.

Covers the opt-in sleep holds: `holdPowerLatchesForSleep()` holds the X4's
battery latch (GPIO13) HIGH and `parkSdBusForSleep()` holds its powered card's
CS (GPIO12) HIGH; after the wake reset, `holdPowerRails()` and `releaseSdRail()`
let go of both without either pad showing anything but HIGH. The X3 (no latch,
gated card rail) and the X4 Pro and X4 Classic cards (SDMMC, gated rail) get no
park; their GPIO1 peripheral rail holds HIGH and comes back without a dip.

The model has no electrical behaviour: whether a held pad really keeps its level
through deep sleep, and the sleep current, still need a logic analyzer and a
meter on each reader.
