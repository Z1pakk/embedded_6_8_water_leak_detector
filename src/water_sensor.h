#pragma once

#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

typedef struct {
    adc_channel_t channel;
    adc_cali_handle_t cali;   // NULL = no calibration, rough mV
    gpio_num_t pin;           // ADC pin, internal pull-up on it during read
    gpio_num_t power_pin; // pin that gives 3.3v to measure the value
} water_sensor_t;

// Only ADC1 pins (GPIO1..GPIO10 on the S3), ADC2 is shared with Wi-Fi.
esp_err_t water_sensor_init(water_sensor_t *a, gpio_num_t pin, gpio_num_t power_pin);

// Blocks ~10 ms, call from a task only.
// Internal pull-up is on only during the read: open signal wire -> reads near max.
esp_err_t water_sensor_read_mv(const water_sensor_t *a, int *mv);