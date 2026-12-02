#pragma once

#include <stdbool.h>
#include "driver/gpio.h"
#include "esp_err.h"

typedef struct {
    gpio_num_t pin;
    bool active_high;   // true: 1 = on. false for LEDs wired to 3V3
} led_t;

esp_err_t led_init(led_t *led, gpio_num_t pin, bool active_high);   // starts OFF
void led_set(const led_t *led, bool on);
void led_toggle(const led_t *led);