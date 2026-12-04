#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "esp_bit_defs.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "app_config.h"
#include "button.h"
#include "buzzer.h"
#include "fsm.h"
#include "journal.h"
#include "power.h"
#include "rgb_led.h"
#include "water_sensor.h"

static const char *LOGS_TAG = "water_leak[main]";

static rgb_led_t s_status_led;          // used by the FSM and the sleep code through a pointer
static water_sensor_t s_water_sensor;   // used by app_main (fast wake path) and ws_task

static StackType_t s_ws_stack[WS_TASK_STACK_SIZE];
static StaticTask_t s_ws_task_buffer;

// Water sensor levels with hysteresis, indexed by the event ws_task sends.
// Stay in a level while stay_low_mv <= mv < stay_high_mv.
typedef struct {
    uint16_t stay_low_mv;
    uint16_t stay_high_mv;
} ws_level_t;

static const ws_level_t WS_LEVELS[] = {
    [EVENT_DRY]  = {.stay_low_mv = 0,                                         .stay_high_mv = WS_DAMP_THRESHOLD_MV},
    [EVENT_DAMP] = {.stay_low_mv = WS_DAMP_THRESHOLD_MV - WS_HYSTERESIS_MV,   .stay_high_mv = WS_LEAK_THRESHOLD_MV},
    [EVENT_LEAK] = {.stay_low_mv = WS_LEAK_THRESHOLD_MV - WS_HYSTERESIS_MV,   .stay_high_mv = UINT16_MAX},
};
static_assert(EVENT_DAMP == EVENT_DRY + 1 && EVENT_LEAK == EVENT_DAMP + 1,
              "water sensor level events must be in order");

// read OK and value a working sensor can give (outside = FAULT: open wire / short)
static bool ws_in_range(esp_err_t read_err, int mv) {
    return read_err == ESP_OK && mv >= WS_FAULT_LOW_MV && mv <= WS_FAULT_HIGH_MV;
}

// working sensor and below the DAMP threshold (fast timer wake-up check, no hysteresis)
static bool ws_is_dry(esp_err_t read_err, int mv) {
    return ws_in_range(read_err, mv) && mv < WS_DAMP_THRESHOLD_MV;
}

// walk WS_LEVELS up/down from the previous level (Schmitt trigger)
static event_t ws_classify(event_t level, int mv) {
    while (level < EVENT_LEAK && mv >= WS_LEVELS[level].stay_high_mv) {
        level++;
    }
    while (level > EVENT_DRY && mv < WS_LEVELS[level].stay_low_mv) {
        level--;
    }
    return level;
}

// param = FSM events queue
static void ws_task(void *param) {
    QueueHandle_t events = param;

    TickType_t last_time = xTaskGetTickCount();
    event_t level = EVENT_DRY;
    bool faulty = false;
    uint8_t good_count = 0;     // good reads in a row while faulty

    event_message_t msg = {
        .source = SOURCE_WATER_SENSOR,
        .event  = level,
    };

    for (;;) {
        int ws_mv = 0;
        const esp_err_t read_err = water_sensor_read_mv(&s_water_sensor, &ws_mv);
        const bool in_range = ws_in_range(read_err, ws_mv);

        if (read_err == ESP_OK) {
            journal_set_mv((uint16_t)ws_mv);
        }

        if (!in_range) {
            if (!faulty) {
                ESP_LOGW(LOGS_TAG, "Sensor fault: %s, mv=%d",
                         read_err == ESP_OK ? "out of range" : esp_err_to_name(read_err), ws_mv);
            }
            faulty = true;
            good_count = 0;
        } else if (faulty) {
            good_count++;
            if (good_count >= WS_FAULT_RECOVER_COUNT) {
                faulty = false;
                ESP_LOGI(LOGS_TAG, "Sensor recovered after %u good reads", (unsigned)good_count);
            }
        }

        msg.ws_mv = (uint16_t)ws_mv;
        if (faulty) {
            msg.event = EVENT_SENSOR_FAULT;
        } else {
            level = ws_classify(level, ws_mv);
            msg.event = level;
        }

        if (xQueueSend(events, &msg, pdMS_TO_TICKS(EVENT_QUEUE_TIMEOUT_MS)) != pdTRUE) {
            ESP_LOGW(LOGS_TAG, "Events queue full, %s dropped", "ws measured value");
        }

        vTaskDelayUntil(&last_time, pdMS_TO_TICKS(WS_TASK_DELAY_MS));
    }
}

// Map a button event to the FSM event (the only place that knows both worlds)
static event_t to_fsm_event(button_event_t event) {
    if (event == BUTTON_EVENT_LONG_PRESS) {
        return EVENT_BUTTON_LONG_PRESS;
    }
    return EVENT_BUTTON_SHORT_PRESS;
}

// Called by the button driver from its task (not ISR) -> plain xQueueSend is fine.
// user_ctx = FSM events queue
static void on_button(button_event_t event, TickType_t held_ticks, void *user_ctx) {
    (void)held_ticks;
    QueueHandle_t events = user_ctx;

    journal_post(REC_BUTTON, (uint16_t)event, 0);

    event_message_t event_msg = { .event = to_fsm_event(event), .source = SOURCE_BUTTON };
    if (xQueueSend(events, &event_msg, 0) != pdTRUE) {
        ESP_LOGW(LOGS_TAG, "Events queue full, %s dropped", button_event_name(event));
    }
}

// This func stops the program if xTaskCreate returns error
// CHANGED: xTaskCreateStatic returns a handle (NULL on failure), not pdPASS
static void check_task_created(TaskHandle_t result, const char *name) {
    if (result == NULL) {
        ESP_LOGE(LOGS_TAG, "Task '%s' was not created", name);
        abort();
    }
}

// Journal + water sensor, then handle the wake reason.
// TASK: timer wake-up -> one measurement; dry -> straight back to sleep (no tasks, no LEDs).
// Returns only when a full start is needed.
// wake_causes = esp_sleep_get_wakeup_causes() bitmap, bit n = esp_sleep_wakeup_cause_t n
static void handle_wakeup(uint32_t wake_causes) {
    // first: wake reason must be the first journal record
    ESP_ERROR_CHECK(journal_init(fsm_state_name));

    power_release_sensor_pin();
    ESP_ERROR_CHECK(water_sensor_init(&s_water_sensor, WS_GPIO, WS_POWER_PIN));

    // after timeout wakeup measure sensor and sleep if nothing changes
    if (wake_causes & BIT(ESP_SLEEP_WAKEUP_TIMER)) {
        int mv = 0;
        const esp_err_t err = water_sensor_read_mv(&s_water_sensor, &mv);
        if (err == ESP_OK) {
            journal_set_mv((uint16_t)mv);
        }
        if (ws_is_dry(err, mv)) {
            power_enter_sleep(NULL);   // never returns
        }
        ESP_LOGW(LOGS_TAG, "Timer wake-up: not dry (mv=%d) -> full start", mv);
    }

    // after button wake-up -> full start and print the report
    if (wake_causes & BIT(ESP_SLEEP_WAKEUP_EXT0)) {
        journal_report();           // queued, printed once log task runs
    }
}

// Full start: pins back from sleep, log task, FSM queue, LED, buzzer, button.
static void init_drivers(void) {
    power_release_pins();

    ESP_ERROR_CHECK(journal_start());
    ESP_ERROR_CHECK(fsm_init(&s_status_led));

    ESP_ERROR_CHECK(rgb_led_init(&s_status_led, LED_R_GPIO, LED_G_GPIO, LED_B_GPIO));
    ESP_ERROR_CHECK(buzzer_init(BUZZER_GPIO));   // before fsm_start: enter_state() uses it

    // FSM queue must exist before this: the button callback sends into it
    const button_config_t button_config = {
        .pin = BUTTON_PIN,
        .debounce_ticks = BUTTON_DEBOUNCE_TICKS,
        .long_press_ticks = BUTTON_LONG_PRESS_TICKS,
        .task_priority = BUTTON_TASK_PRIORITY,
        .on_event = on_button,
        .user_ctx = fsm_queue(),
    };
    ESP_ERROR_CHECK(button_init(&button_config));
}

// App tasks + all tasks into the stack report.
static void start_tasks(void) {
    TaskHandle_t ws_handle = xTaskCreateStaticPinnedToCore(ws_task, "ws_task", WS_TASK_STACK_SIZE, fsm_queue(),
                                                           WS_TASK_PRIORITY, s_ws_stack, &s_ws_task_buffer, 1);
    check_task_created(ws_handle, "ws_task");

    ESP_ERROR_CHECK(fsm_start());

    journal_register_task("ws_task", ws_handle);
    journal_register_task("fsm_task", fsm_task_handle());
    journal_register_task("rgb_led", rgb_led_task_handle());
    journal_register_task("btn_task", button_task_handle());
}

void app_main() {
    handle_wakeup(esp_sleep_get_wakeup_causes());   // may go back to sleep and never return

    ESP_LOGI(LOGS_TAG, "App initialization started");

    // raise main priority so new tasks don't preempt us while we create them
    const UBaseType_t main_prio = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, PRIORITY_MAIN);

    init_drivers();
    start_tasks();

    vTaskPrioritySet(NULL, main_prio);

    ESP_LOGI(LOGS_TAG, "App initialization finished");
}
