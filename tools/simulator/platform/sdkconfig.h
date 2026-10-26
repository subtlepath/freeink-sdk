#pragma once

// FreeInk simulator — sdkconfig shim. The host has no power-management
// framework, so PM-lock code compiles out as it does on non-PM device builds.

#define CONFIG_PM_ENABLE 0
