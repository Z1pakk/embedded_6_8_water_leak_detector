#pragma once

#include "driver/gpio.h"
#include "esp_err.h"

// Passive buzzer driven by LEDC square wave (LEDC_TIMER_1, LEDC_CHANNEL_3).
// Only one buzzer supported. Starts silent.
esp_err_t buzzer_init(gpio_num_t pin);
esp_err_t buzzer_on(void);
esp_err_t buzzer_off(void);     // duty 0 -> pin LOW, silent, no current
esp_err_t buzzer_sleep(void);   // before deep sleep: stop LEDC, pin idles LOW (caller holds it)
