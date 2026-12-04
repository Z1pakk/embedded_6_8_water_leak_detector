#pragma once

// Journal + statistics + logging task (single instance).
//
// - Statistics and the last 16 records live in RTC memory: kept across deep sleep,
//   cleared on power-on (checked with a magic number).
// - Records are posted through a queue; only the logging task writes the journal.
// - Statistics are protected by a mutex.
// - Leaks are counted through a counting semaphore, so none are lost.
// - Time = ms since power-on (RTC clock, keeps running in deep sleep).

#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef enum {
    REC_STATE,      // a = from state, b = to state
    REC_BUTTON,     // a = button_event_t
    REC_LEAK,       // a = mv (filled by journal)
    REC_FAULT,      // a = mv (filled by journal)
    REC_SLEEP,      // a = 1: button wake-up off (button held)
    REC_WAKE,       // a = esp_sleep_get_wakeup_causes() bitmap
    REC_COUNT
} rec_type_t;

// Turns a state number into a name for the report (journal knows nothing about the FSM).
typedef const char *(*journal_state_name_fn)(uint16_t state);

// Call first in app_main, before any task: checks saved data, counts boot/wake,
// writes the wake reason as the first record. Does NOT start the logging task
// (fast timer wake-up path goes back to sleep without it).
esp_err_t journal_init(journal_state_name_fn state_name);

// Starts the logging task (full start only).
esp_err_t journal_start(void);

// Right before deep sleep, from any task: writes pending records, counts pending leaks,
// then writes REC_SLEEP (a = 1 if button wake-up is off because the button is held).
void journal_prepare_sleep(uint16_t button_wake_off);

// Any task. Non-blocking: if the queue is full, the record is dropped with a warning.
void journal_post(rec_type_t type, uint16_t a, uint16_t b);

// Any task. Counts one leak (counting semaphore, never lost) and posts REC_LEAK.
void journal_leak(void);

// Any task. Updates last and max ADC value (mutex).
void journal_set_mv(uint16_t mv);

// Any task. Resets statistics (mutex). The journal itself is kept.
void journal_reset_stats(void);

// Any task. Asks the logging task to print the report.
void journal_report(void);

// Add a task to the stack report. Call from app_main after creating the task.
void journal_register_task(const char *name, TaskHandle_t handle);
