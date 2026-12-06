#pragma once
#include "fake.h"
[[noreturn]] inline void esp_restart() { throw fake::Restarted{}; }
