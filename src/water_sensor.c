#include "water_sensor.h"

#include <esp_log.h>

#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define WS_IN_ATTEN ADC_ATTEN_DB_12   // ~0..3.1 V

// one ADC1 unit, shared by all inputs (it can only be created once)
static adc_oneshot_unit_handle_t s_unit;

esp_err_t water_sensor_init(water_sensor_t *a, gpio_num_t pin, gpio_num_t power_pin) {
    if (a == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    adc_unit_t unit;
    esp_err_t err = adc_oneshot_io_to_channel(pin, &unit, &a->channel);
    if (err != ESP_OK) {
        return err;
    }
    if (unit != ADC_UNIT_1) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (s_unit == NULL) {
        const adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = ADC_UNIT_1 };
        err = adc_oneshot_new_unit(&unit_cfg, &s_unit);
        if (err != ESP_OK) {
            return err;
        }
    }

    const adc_oneshot_chan_cfg_t ch_cfg = {
        .atten = WS_IN_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_oneshot_config_channel(s_unit, a->channel, &ch_cfg);
    if (err != ESP_OK) {
        return err;
    }

    const adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .chan = a->channel,
        .atten = WS_IN_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &a->cali) != ESP_OK) {
        a->cali = NULL;   // chip has no calibration data, fall back to rough mV
    }

    // floating between reads: no leak current through the sensor
    a->pin = pin;
    err = gpio_set_pull_mode(pin, GPIO_FLOATING);
    if (err != ESP_OK) {
        return err;
    }

    a->power_pin = power_pin;
    const gpio_config_t pwr_cfg = {
        .pin_bit_mask = 1ULL << power_pin,
        .mode = GPIO_MODE_OUTPUT,
    };
    err = gpio_config(&pwr_cfg);
    if (err != ESP_OK) {
        return err;
    }

    gpio_set_level(power_pin, 0);

    return ESP_OK;
}

esp_err_t water_sensor_read_mv(const water_sensor_t *a, int *mv) {
    // pull-up: dry sensor still pulls S to GND, open S wire reads near max (FAULT)
    esp_err_t err = gpio_set_pull_mode(a->pin, GPIO_PULLUP_ONLY);
    if (err != ESP_OK) {
        return err;
    }
    gpio_set_level(a->power_pin, 1);
    vTaskDelay(pdMS_TO_TICKS(10));        // let the output settle

    int raw = 0;
    err = adc_oneshot_read(s_unit, a->channel, &raw);

    gpio_set_level(a->power_pin, 0);      // always off, even on error
    gpio_set_pull_mode(a->pin, GPIO_FLOATING);   // no leak current between reads
    if (err != ESP_OK) {
        return err;
    }
    if (a->cali == NULL) {
        *mv = raw * 3100 / 4095;
        return ESP_OK;
    }
    return adc_cali_raw_to_voltage(a->cali, raw, mv);
}