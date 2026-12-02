#include "led.h"

esp_err_t led_init(led_t *led, gpio_num_t pin, bool active_high) {
    if (led == NULL || !GPIO_IS_VALID_OUTPUT_GPIO(pin)) {
        return ESP_ERR_INVALID_ARG;
    }
    led->pin = pin;
    led->active_high = active_high;

    const gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io_conf);
    if (err == ESP_OK) {
        led_set(led, false);
    }
    return err;
}

void led_set(const led_t *led, bool on) {
    gpio_set_level(led->pin, on == led->active_high);
}

void led_toggle(const led_t *led) {
    gpio_set_level(led->pin, !led->active_high);
}