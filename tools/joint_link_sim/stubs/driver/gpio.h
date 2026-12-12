/* Host stand-in: MISO pull-up only. */
#pragma once
#include "../Arduino.h"
typedef int gpio_num_t;
esp_err_t gpio_pullup_en(gpio_num_t pin);
