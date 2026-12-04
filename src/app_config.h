#pragma once

// All app settings in one place: pins, thresholds, timings, tasks.

#include <assert.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"

// ---------- pins ----------

// RGB LED (common cathode)
#define LED_R_GPIO GPIO_NUM_17
#define LED_G_GPIO GPIO_NUM_16
#define LED_B_GPIO GPIO_NUM_15

// passive buzzer, S -> GPIO10
#define BUZZER_GPIO GPIO_NUM_10

// button, active LOW (internal pull-up), must be RTC IO (0..21) for deep sleep wake-up
#define BUTTON_PIN GPIO_NUM_3

// water sensor
#define WS_POWER_PIN GPIO_NUM_4
#define WS_GPIO      GPIO_NUM_5   // must be an ADC1 pin

static_assert(WS_GPIO >= GPIO_NUM_1 && WS_GPIO <= GPIO_NUM_10,
              "WS_GPIO must be an ADC1 pin (GPIO1..GPIO10 on ESP32-S3)");
static_assert(BUTTON_PIN <= GPIO_NUM_21, "BUTTON_PIN must be RTC IO (0..21) to wake from deep sleep");

// ---------- button ----------

#define BUTTON_TASK_PRIORITY    ((UBaseType_t)10)
#define BUTTON_LONG_PRESS_TICKS pdMS_TO_TICKS(2000)   // TASK: long press >= 2 s
#define BUTTON_DEBOUNCE_TICKS   pdMS_TO_TICKS(50)

// ---------- water sensor (calibrate on the real sensor) ----------

#define WS_DAMP_THRESHOLD_MV UINT16_C(300)
#define WS_LEAK_THRESHOLD_MV UINT16_C(600)
#define WS_HYSTERESIS_MV     UINT16_C(50)    // go down only this much below threshold

static_assert(WS_HYSTERESIS_MV < WS_DAMP_THRESHOLD_MV &&
              WS_DAMP_THRESHOLD_MV + WS_HYSTERESIS_MV <= WS_LEAK_THRESHOLD_MV,
              "hysteresis too big for thresholds");

// FAULT: values a working sensor can't give.
// With the read-time pull-up, open S wire reads near max. Dry reads ~0, so low check is off.
#define WS_FAULT_LOW_MV        UINT16_C(0)     // 0 = off (dry sensor reads ~0)
#define WS_FAULT_HIGH_MV       UINT16_C(3000)  // above = open S wire (pull-up) or short to 3V3
#define WS_FAULT_RECOVER_COUNT UINT8_C(3)      // good reads in a row to leave FAULT

static_assert(WS_FAULT_LOW_MV < WS_FAULT_HIGH_MV, "fault limits wrong");
static_assert(WS_FAULT_RECOVER_COUNT > 0, "need at least 1 good read to recover");

#define WS_TASK_DELAY_MS     UINT16_C(500)   // TASK: measure every 500 ms
#define WS_SILENT_TIMEOUT_MS UINT32_C(2000)  // no sensor message this long -> FAULT (TIMEOUT)

// ---------- deep sleep ----------

#define SLEEP_AFTER_QUIET_MS UINT32_C(20000)  // DRY and no button this long -> sleep
#define SLEEP_TIMER_WAKE_S   UINT32_C(15)     // timer wake-up period

// ---------- events queue (sensor + button -> FSM) ----------

#define EVENT_QUEUE_LENGTH     UINT8_C(10)
#define EVENT_QUEUE_TIMEOUT_MS UINT32_C(1000)

// ---------- tasks ----------

#define PRIORITY_MAIN       ((UBaseType_t)20)   // app_main while creating tasks

#define WS_TASK_STACK_SIZE  UINT32_C(3048)
#define WS_TASK_PRIORITY    ((UBaseType_t)5)

#define FSM_TASK_STACK_SIZE UINT32_C(3048)
#define FSM_TASK_PRIORITY   ((UBaseType_t)10)

static_assert(WS_TASK_STACK_SIZE >= configMINIMAL_STACK_SIZE, "ws_task stack too small");
static_assert(FSM_TASK_STACK_SIZE >= configMINIMAL_STACK_SIZE, "fsm_task stack too small");
