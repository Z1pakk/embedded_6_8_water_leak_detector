#include <assert.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include <stdatomic.h>
#include "esp_log.h"
#include "led.h"
#include "water_sensor.h"

#include "freertos/FreeRTOS.h"   // must come first: BaseType_t, pdPASS
#include "freertos/task.h"       // xTaskCreatePinnedToCore
#include "freertos/semphr.h"

// LOGS TAG
static const char *LOGS_TAG = "water_leak[main]";

// LED
static led_t s_alarm_led;
#define LED_GPIO GPIO_NUM_15

// Water sensor
static water_sensor_t s_water_sensor;
#define WS_POWER_PIN GPIO_NUM_4
#define WS_GPIO GPIO_NUM_5 // should be GPIO 0-10 to use ADC1 pin
#define WS_LEAK_THRESHOLD_MV UINT16_C(800)

static_assert(WS_GPIO >= GPIO_NUM_1 && WS_GPIO <= GPIO_NUM_10,
              "WS_GPIO must be an ADC1 pin (GPIO1..GPIO10 on ESP32-S3)");

// Water sensor task
#define WS_TASK_STACK_SIZE UINT32_C(3048)
#define WS_TASK_PRIORITY ((UBaseType_t)5)
#define WS_TASK_DELAY_MS UINT16_C(500)
static StackType_t s_ws_stack[WS_TASK_STACK_SIZE];
static StaticTask_t s_ws_task_buffer;

static_assert(WS_TASK_STACK_SIZE >= configMINIMAL_STACK_SIZE, "ws_task stack too small");



// This func stops the program if xTaskCreate returns error
// CHANGED: xTaskCreateStatic returns a handle (NULL on failure), not pdPASS
static void check_task_created(TaskHandle_t result, const char *name) {
    if (result == NULL) {
        ESP_LOGE(LOGS_TAG, "Task '%s' was not created (not enough heap?)", name);
        abort();
    }
}

void ws_task(void *param) {
    (void) param;

    for (;;) {
        int ws_mv = 0;
        water_sensor_read_mv(&s_water_sensor, &ws_mv);

        if (ws_mv >= WS_LEAK_THRESHOLD_MV) {
            led_set(&s_alarm_led, true);

            ESP_LOGI(LOGS_TAG, "LEAK_THRESHOLD_MV: %d", ws_mv);
        } else {
            ESP_LOGI(LOGS_TAG, "NO_LEAK_MV: %d", ws_mv);

            led_set(&s_alarm_led, false);
        }

        vTaskDelay(pdMS_TO_TICKS(WS_TASK_DELAY_MS));
    }
}

void app_main() {
    ESP_LOGI(LOGS_TAG, "App started");

    ESP_ERROR_CHECK(led_init(&s_alarm_led, LED_GPIO, true));

    ESP_ERROR_CHECK(water_sensor_init(&s_water_sensor, WS_GPIO, WS_POWER_PIN));

    check_task_created(xTaskCreateStaticPinnedToCore(ws_task, "ws_task", WS_TASK_STACK_SIZE, NULL, WS_TASK_PRIORITY, s_ws_stack, &s_ws_task_buffer, 1), "task_adc");

    ESP_LOGI(LOGS_TAG, "App finished");
}
