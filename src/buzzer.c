#include "buzzer.h"

#include "driver/ledc.h"

#define BUZ_SPEED_MODE LEDC_LOW_SPEED_MODE
#define BUZ_TIMER      LEDC_TIMER_1      // own timer = own frequency (RGB LED uses TIMER_0)
#define BUZ_CHANNEL    LEDC_CHANNEL_3    // 0..2 used by RGB LED
#define BUZ_RES        LEDC_TIMER_8_BIT  // duty 0..255
#define BUZ_FREQ_HZ    2700              // tone, try 2000..4000 and pick the loudest
#define BUZ_DUTY_ON    128               // 50% = square wave

esp_err_t buzzer_init(gpio_num_t pin) {
    if (!GPIO_IS_VALID_OUTPUT_GPIO(pin)) {
        return ESP_ERR_INVALID_ARG;
    }

    const ledc_timer_config_t timer_conf = {
        .speed_mode      = BUZ_SPEED_MODE,
        .timer_num       = BUZ_TIMER,
        .duty_resolution = BUZ_RES,
        .freq_hz         = BUZ_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_conf);
    if (err != ESP_OK) {
        return err;
    }

    const ledc_channel_config_t ch_conf = {
        .gpio_num   = pin,
        .speed_mode = BUZ_SPEED_MODE,
        .channel    = BUZ_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = BUZ_TIMER,
        .duty       = 0,                 // start silent
        .hpoint     = 0,
    };
    return ledc_channel_config(&ch_conf);
}

static esp_err_t set_duty(uint32_t duty) {
    esp_err_t err = ledc_set_duty(BUZ_SPEED_MODE, BUZ_CHANNEL, duty);
    if (err != ESP_OK) {
        return err;
    }
    return ledc_update_duty(BUZ_SPEED_MODE, BUZ_CHANNEL);
}

esp_err_t buzzer_on(void) {
    return set_duty(BUZ_DUTY_ON);
}

esp_err_t buzzer_off(void) {
    return set_duty(0);
}

esp_err_t buzzer_sleep(void) {
    return ledc_stop(BUZ_SPEED_MODE, BUZ_CHANNEL, 0);   // output idles LOW
}
