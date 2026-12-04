#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"      // TickType_t
#include "freertos/task.h"          // TaskHandle_t

typedef struct { uint8_t r, g, b; } rgb_color_t;

#define RGB_OFF    ((rgb_color_t){0,   0,   0})
#define RGB_RED    ((rgb_color_t){255, 0,   0})
#define RGB_GREEN  ((rgb_color_t){0,   255, 0})
#define RGB_YELLOW ((rgb_color_t){255, 150, 0})
#define RGB_BLUE ((rgb_color_t){0, 0, 255})

typedef struct {
    ledc_channel_t ch[3];

    // wanted, written by API (color, half_period, restart, shown: guarded by a critical section)
    rgb_color_t color;
    TickType_t half_period;     // ticks between flips, 0 = hold
    bool restart;               // blink() asks task to restart phase

    // runtime, internal task only
    bool lit;                   // blink phase
    TickType_t last_flip;
    rgb_color_t shown;          // what LEDC outputs now
} rgb_led_t;

// Starts OFF, hold. Creates an internal task that applies changes to the LED
// (up to 20 ms later). Only one LED supported. `led` must live forever (static/global).
esp_err_t rgb_led_init(rgb_led_t *led, gpio_num_t r, gpio_num_t g, gpio_num_t b);
esp_err_t rgb_led_set(rgb_led_t *led, rgb_color_t c);          // change color, keep mode
esp_err_t rgb_led_blink(rgb_led_t *led, uint32_t period_ms);   // blink current color
esp_err_t rgb_led_hold(rgb_led_t *led);                        // steady current color

// Before deep sleep: all channels off right now (not via the task), pins idle LOW.
// Caller then holds the pins with gpio_hold_en().
esp_err_t rgb_led_sleep(rgb_led_t *led);

// Internal LED task, for stack reports. NULL before rgb_led_init.
TaskHandle_t rgb_led_task_handle(void);
