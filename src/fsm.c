#include "fsm.h"

#include <assert.h>
#include <stdbool.h>

#include "app_config.h"
#include "buzzer.h"
#include "esp_log.h"
#include "journal.h"
#include "power.h"

static const char *TAG = "water_leak[fsm]";

typedef enum {
    STATE_DRY,
    STATE_DAMP,
    STATE_LEAK,
    STATE_LEAK_MEMORY,
    STATE_FAULT,
    STATE_COUNT
} leak_state_t;

typedef struct {
    bool handled; // is event handled
    leak_state_t next;
    void (*action)(void);
} transition_t;

typedef struct {
    leak_state_t state;
    TickType_t last_ws_tick;
    TickType_t quiet_since;     // last state change or button press (sleep timer)
} fsm_t;

typedef struct {
    const char *name;
    rgb_color_t led_color;
    uint16_t blink_ms;      // 0 = hold
    bool buzzer;            // buzzer sounds on entering this state
} state_info_t;

static const char *const SOURCE_NAMES[] = {
    [SOURCE_SYSTEM]       = "SYSTEM",
    [SOURCE_WATER_SENSOR] = "WATER_SENSOR",
    [SOURCE_BUTTON]       = "BUTTON",
};
static_assert(sizeof(SOURCE_NAMES) / sizeof(SOURCE_NAMES[0]) == SOURCE_COUNT, "define a name for each source");

static const char *const EVENT_NAMES[] = {
    [EVENT_DRY] = "DRY",
    [EVENT_DAMP] = "DAMP",
    [EVENT_LEAK] = "LEAK",
    [EVENT_BUTTON_SHORT_PRESS] = "BUTTON SHORT PRESS",
    [EVENT_BUTTON_LONG_PRESS] = "BUTTON LONG PRESS",
    [EVENT_SENSOR_FAULT] = "SENSOR FAULT",
    [EVENT_TIMEOUT] = "TIMEOUT",
};
static_assert(sizeof(EVENT_NAMES) / sizeof(EVENT_NAMES[0]) == EVENT_COUNT, "define a name for each event");

static const state_info_t STATES[] = {
    [STATE_DRY]         = {.name = "DRY",         .led_color = RGB_GREEN,  .blink_ms = 2000, .buzzer = false},
    [STATE_DAMP]        = {.name = "DAMP",        .led_color = RGB_YELLOW, .blink_ms = 0,    .buzzer = false},
    [STATE_LEAK]        = {.name = "LEAK",        .led_color = RGB_RED,    .blink_ms = 1000, .buzzer = true},
    [STATE_LEAK_MEMORY] = {.name = "LEAK_MEMORY", .led_color = RGB_RED,    .blink_ms = 0,    .buzzer = false},
    [STATE_FAULT]       = {.name = "FAULT",       .led_color = RGB_BLUE,   .blink_ms = 250,  .buzzer = false},
};
static_assert(sizeof(STATES) / sizeof(STATES[0]) == STATE_COUNT, "description for each state");

static rgb_led_t *s_led;

static StaticQueue_t s_queue_struct;
static uint8_t s_queue_storage[EVENT_QUEUE_LENGTH * sizeof(event_message_t)];
static QueueHandle_t s_events;

static StackType_t s_fsm_stack[FSM_TASK_STACK_SIZE];
static StaticTask_t s_fsm_task_buffer;
static TaskHandle_t s_fsm_task;

// ---------- actions ----------

static void act_dry(void) {
    ESP_LOGI(TAG, "WATER SENSOR IS DRY.");
}

static void act_damp(void) {
    ESP_LOGI(TAG, "WATER SENSOR IS DAMPED.");
}

static void act_leak(void) {
    ESP_LOGI(TAG, "WATER SENSOR IS LEAKED.");
    journal_leak();
}

static void act_leak_memory(void) {
    ESP_LOGI(TAG, "WATER SENSOR IS LEAK MEMORY.");
}

static void act_fault(void) {
    ESP_LOGI(TAG, "WATER SENSOR IS FAULT.");
    journal_post(REC_FAULT, 0, 0);
}

// short press without alarm: print report
static void act_report(void) {
    journal_report();
}

// long press (any state): reset statistics
static void act_reset_stats(void) {
    journal_reset_stats();
}

// short press during alarm: silence buzzer, LED keeps blinking (state stays LEAK)
static void act_buzzer_mute(void) {
    buzzer_off();
    ESP_LOGI(TAG, "BUZZER MUTED.");
}

static const transition_t TRANSITIONS[STATE_COUNT][EVENT_COUNT] = {
    [STATE_DRY] = {
        [EVENT_DAMP] = {.handled = true, .next = STATE_DAMP, .action = act_damp},
        [EVENT_LEAK] ={.handled = true, .next = STATE_LEAK,    .action = act_leak},
        [EVENT_BUTTON_SHORT_PRESS] = {.handled = true, .next = STATE_DRY, .action = act_report},
        [EVENT_BUTTON_LONG_PRESS]  = {.handled = true, .next = STATE_DRY, .action = act_reset_stats},
        [EVENT_SENSOR_FAULT] = {.handled = true, .next = STATE_FAULT, .action = act_fault},
        [EVENT_TIMEOUT]      = {.handled = true, .next = STATE_FAULT, .action = act_fault}
    },
    [STATE_DAMP] = {
        [EVENT_DRY]  ={.handled = true, .next = STATE_DRY,    .action = act_dry},
        [EVENT_LEAK] ={.handled = true, .next = STATE_LEAK,    .action = act_leak},
        [EVENT_BUTTON_SHORT_PRESS] = {.handled = true, .next = STATE_DAMP, .action = act_report},
        [EVENT_BUTTON_LONG_PRESS]  = {.handled = true, .next = STATE_DAMP, .action = act_reset_stats},
        [EVENT_SENSOR_FAULT] = {.handled = true, .next = STATE_FAULT, .action = act_fault},
        [EVENT_TIMEOUT]      = {.handled = true, .next = STATE_FAULT, .action = act_fault}
    },
    [STATE_LEAK] = {
        [EVENT_DRY]  ={.handled = true, .next = STATE_LEAK_MEMORY,    .action = act_leak_memory},
        [EVENT_DAMP] ={.handled = true, .next = STATE_LEAK_MEMORY,    .action = act_leak_memory},
        [EVENT_BUTTON_SHORT_PRESS] = {.handled = true, .next = STATE_LEAK, .action = act_buzzer_mute},
        [EVENT_BUTTON_LONG_PRESS]  = {.handled = true, .next = STATE_LEAK, .action = act_reset_stats},
        [EVENT_SENSOR_FAULT] = {.handled = true, .next = STATE_FAULT, .action = act_fault},
        [EVENT_TIMEOUT]      = {.handled = true, .next = STATE_FAULT, .action = act_fault}
    },
    [STATE_LEAK_MEMORY] = {
        [EVENT_LEAK] ={.handled = true, .next = STATE_LEAK,    .action = act_leak},
        [EVENT_BUTTON_SHORT_PRESS] = {.handled = true, .next = STATE_DRY},
        [EVENT_BUTTON_LONG_PRESS]  = {.handled = true, .next = STATE_LEAK_MEMORY, .action = act_reset_stats},
        [EVENT_SENSOR_FAULT] = {.handled = true, .next = STATE_FAULT, .action = act_fault},
        [EVENT_TIMEOUT]      = {.handled = true, .next = STATE_FAULT, .action = act_fault}
    },
    [STATE_FAULT] = {
        [EVENT_DRY]  = {.handled = true, .next = STATE_DRY,  .action = act_dry},
        [EVENT_DAMP] = {.handled = true, .next = STATE_DAMP, .action = act_damp},
        [EVENT_LEAK] = {.handled = true, .next = STATE_LEAK, .action = act_leak},
        [EVENT_BUTTON_SHORT_PRESS] = {.handled = true, .next = STATE_FAULT, .action = act_report},
        [EVENT_BUTTON_LONG_PRESS]  = {.handled = true, .next = STATE_FAULT, .action = act_reset_stats},
    },
};

// ---------- machine ----------

static void enter_state(fsm_t *fsm, leak_state_t state) {
    const state_info_t *info = &STATES[state];
    fsm->state = state;
    fsm->quiet_since = xTaskGetTickCount();

    rgb_led_set(s_led, info->led_color);
    if (info->blink_ms == 0) {
        rgb_led_hold(s_led);
    } else {
        rgb_led_blink(s_led, info->blink_ms);
    }

    if (info->buzzer) {
        buzzer_on();
    } else {
        buzzer_off();
    }
}

static void dispatch(fsm_t *fsm, event_message_t event_message) {
    if (fsm->state >= STATE_COUNT || event_message.event >= EVENT_COUNT || event_message.source >= SOURCE_COUNT) {
        ESP_LOGE(TAG, "Incorrect state %d, event %d or source %d",
                 (int)fsm->state, (int)event_message.event, (int)event_message.source);
        return;
    }

    const transition_t *t = &TRANSITIONS[fsm->state][event_message.event];
    if (!t->handled) {
        return;
    }

    if (t->action != NULL) {
        t->action();
    }

    if (t->next != fsm->state) {
        ESP_LOGI(TAG, "%s --%s(%s)--> %s", STATES[fsm->state].name, EVENT_NAMES[event_message.event],
                 SOURCE_NAMES[event_message.source], STATES[t->next].name);
        journal_post(REC_STATE, (uint16_t)fsm->state, (uint16_t)t->next);
        enter_state(fsm, t->next);
    }
}

// ESP_ERR_TIMEOUT = queue empty for EVENT_QUEUE_TIMEOUT_MS (just a wake-up to check the sensor timeout)
static esp_err_t wait_event(event_message_t *event_message) {
    if (xQueueReceive(s_events, event_message, pdMS_TO_TICKS(EVENT_QUEUE_TIMEOUT_MS)) != pdPASS) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

static void fsm_task(void *arg) {
    (void)arg;
    fsm_t fsm;
    enter_state(&fsm, STATE_DRY);
    ESP_LOGI(TAG, "Start in state %s", STATES[fsm.state].name);
    fsm.last_ws_tick = xTaskGetTickCount();

    for (;;) {
        event_message_t msg;
        const esp_err_t err = wait_event(&msg);

        if (err == ESP_OK && msg.source == SOURCE_WATER_SENSOR) {
            fsm.last_ws_tick = xTaskGetTickCount();
        }
        if (err == ESP_OK && msg.source == SOURCE_BUTTON) {
            fsm.quiet_since = xTaskGetTickCount();
        }

        // sensor silent too long (ws_task hung) -> TIMEOUT
        if (xTaskGetTickCount() - fsm.last_ws_tick > pdMS_TO_TICKS(WS_SILENT_TIMEOUT_MS)) {
            dispatch(&fsm, (event_message_t){.source = SOURCE_SYSTEM, .event = EVENT_TIMEOUT});
            fsm.last_ws_tick = xTaskGetTickCount();   // don't spam
        }

        if (err == ESP_OK) {
            dispatch(&fsm, msg);
        }

        // TASK: 20 s DRY and no button -> deep sleep (never in DAMP/LEAK/LEAK_MEMORY/FAULT)
        if (fsm.state == STATE_DRY &&
            xTaskGetTickCount() - fsm.quiet_since >= pdMS_TO_TICKS(SLEEP_AFTER_QUIET_MS)) {
            power_enter_sleep(s_led);   // never returns
        }
    }
}

// ---------- public ----------

esp_err_t fsm_init(rgb_led_t *led) {
    if (led == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_events != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_led = led;
    s_events = xQueueCreateStatic(EVENT_QUEUE_LENGTH, sizeof(event_message_t), s_queue_storage, &s_queue_struct);
    return s_events != NULL ? ESP_OK : ESP_FAIL;
}

QueueHandle_t fsm_queue(void) {
    return s_events;
}

esp_err_t fsm_start(void) {
    if (s_events == NULL || s_fsm_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_fsm_task = xTaskCreateStaticPinnedToCore(fsm_task, "fsm_task", FSM_TASK_STACK_SIZE, NULL,
                                               FSM_TASK_PRIORITY, s_fsm_stack, &s_fsm_task_buffer, 1);
    return s_fsm_task != NULL ? ESP_OK : ESP_FAIL;
}

TaskHandle_t fsm_task_handle(void) {
    return s_fsm_task;
}

const char *fsm_state_name(uint16_t state) {
    return state < STATE_COUNT ? STATES[state].name : "?";
}
