/* Host stand-in. Each simulated board has its own clock: the node's runs
 * 40 ppm fast with an offset, so the test shows no clock sync is needed. */
#pragma once
#include <cstdint>
int64_t esp_timer_get_time(void);
