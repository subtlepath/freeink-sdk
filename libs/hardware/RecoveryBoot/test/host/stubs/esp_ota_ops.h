#pragma once
#include "esp_partition.h"
inline const esp_partition_t* esp_ota_get_running_partition() { return fake::world().running == 0 ? &kOta0 : &kOta1; }
