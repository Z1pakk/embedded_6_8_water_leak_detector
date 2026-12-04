#include "power.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <unistd.h>     // fsync

#include "app_config.h"
#include "buzzer.h"
#include "driver/rtc_io.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "journal.h"

static const char *TAG = "water_leak[power]";

// outputs driven by LEDC: forced LOW and held during deep sleep
static const gpio_num_t SLEEP_HOLD_PINS[] = {LED_R_GPIO, LED_G_GPIO, LED_B_GPIO, BUZZER_GPIO};
#define SLEEP_HOLD_PIN_COUNT (sizeof(SLEEP_HOLD_PINS) / sizeof(SLEEP_HOLD_PINS[0]))

// Monitor port flush: push stdio buffer out and wait until the last byte is sent
// (otherwise deep sleep cuts off the end of the log).
static void console_flush(void) {
    fflush(stdout);
    fsync(fileno(stdout));
}

void power_release_sensor_pin(void) {
    gpio_hold_dis(WS_POWER_PIN);
}

void power_release_pins(void) {
    for (size_t i = 0; i < SLEEP_HOLD_PIN_COUNT; i++) {
        gpio_hold_dis(SLEEP_HOLD_PINS[i]);
    }
    rtc_gpio_deinit(BUTTON_PIN);
}

void power_enter_sleep(rgb_led_t *led) {
    // TASK: all outputs off before sleep, sensor power pin fixed LOW
    if (led != NULL) {
        rgb_led_sleep(led);
        buzzer_sleep();
        for (size_t i = 0; i < SLEEP_HOLD_PIN_COUNT; i++) {
            gpio_hold_en(SLEEP_HOLD_PINS[i]);
        }
    }
    gpio_set_level(WS_POWER_PIN, 0);
    gpio_hold_en(WS_POWER_PIN);     // all held pins are RTC IO (0..21): hold works in deep sleep

    // button: active LOW, RTC pull-up keeps it HIGH in sleep
    rtc_gpio_init(BUTTON_PIN);
    rtc_gpio_set_direction(BUTTON_PIN, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pulldown_dis(BUTTON_PIN);
    rtc_gpio_pullup_en(BUTTON_PIN);
    esp_rom_delay_us(50);                       // pull-up settle before reading the level

    // TASK: held/stuck button must not wake us again and again -> timer only
    const bool button_held = rtc_gpio_get_level(BUTTON_PIN) == 0;
    if (!button_held) {
        esp_sleep_enable_ext0_wakeup(BUTTON_PIN, 0);
    }
    esp_sleep_enable_timer_wakeup((uint64_t)SLEEP_TIMER_WAKE_S * 1000000ULL);

    journal_prepare_sleep(button_held ? 1 : 0);

    ESP_LOGI(TAG, "Deep sleep, awake %" PRId64 " ms%s", esp_timer_get_time() / 1000,
             button_held ? " (button held: timer wake-up only)" : "");

    console_flush();
    esp_deep_sleep_start();
}
