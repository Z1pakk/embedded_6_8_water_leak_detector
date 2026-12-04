#pragma once

// Deep sleep: outputs off and held, wake-up by timer and button, journal flush.

#include "rgb_led.h"

// Wake-up: sensor power pin was held LOW in sleep -> release before water_sensor_init().
void power_release_sensor_pin(void);

// Full start: release LED/buzzer pins held in sleep, give the button pin back to the digital GPIO.
void power_release_pins(void);

// Goes to deep sleep, never returns.
// led = NULL: fast timer wake-up path, LEDC was never started (output pins are still held).
void power_enter_sleep(rgb_led_t *led) __attribute__((noreturn));
