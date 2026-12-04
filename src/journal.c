#include "journal.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>

#include "esp_attr.h"
#include "esp_bit_defs.h"   // BIT()
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

static const char *TAG = "water_leak[journal]";

#define PERSIST_MAGIC      UINT32_C(0x1EAC2025)
#define JOURNAL_SIZE       16
#define MAX_TASKS          8

#define LOG_QUEUE_LENGTH   16
#define LOG_TASK_STACK     UINT32_C(4096)    // printf in report needs room
#define LOG_TASK_PRIORITY  ((UBaseType_t)2)  // lowest of the app: logging must not delay alarms
#define LOG_TASK_CORE      1
#define LOG_WAKE_MS        UINT32_C(1000)    // wake at least this often to count leaks
#define LEAK_SEM_MAX       32

// ---------- data kept across deep sleep ----------

typedef struct {
    int64_t  time_ms;
    uint8_t  type;          // rec_type_t
    uint16_t a, b;
} journal_rec_t;

typedef struct {
    uint32_t boot_count;
    uint32_t wake_count;
    uint32_t leak_count;
    int64_t  last_leak_ms;  // -1 = never
    uint16_t last_mv;
    uint16_t max_mv;
} stats_t;

typedef struct {
    uint32_t magic;                     // TASK: saved data checked with magic
    stats_t stats;                      // protected by s_stats_lock
    journal_rec_t rec[JOURNAL_SIZE];    // ring buffer, protected by s_stats_lock
    uint8_t head;                       // next write slot
    uint8_t count;                      // 0..JOURNAL_SIZE
} persist_t;

// NOINIT: never cleared by the system, survives deep sleep; garbage after power-on -> magic check
static RTC_NOINIT_ATTR persist_t s_persist;

// ---------- runtime (normal RAM, rebuilt every boot) ----------

typedef enum {
    MSG_RECORD,
    MSG_REPORT,
} msg_kind_t;

typedef struct {
    uint8_t kind;           // msg_kind_t
    journal_rec_t rec;      // for MSG_RECORD
} log_msg_t;

typedef struct {
    const char *name;
    TaskHandle_t handle;
} task_entry_t;

static StaticQueue_t s_queue_struct;
static uint8_t s_queue_storage[LOG_QUEUE_LENGTH * sizeof(log_msg_t)];
static QueueHandle_t s_queue;

static StaticSemaphore_t s_stats_lock_buf;
static SemaphoreHandle_t s_stats_lock;      // stats + journal ring + task list

static StaticSemaphore_t s_leak_sem_buf;
static SemaphoreHandle_t s_leak_sem;        // one give per leak

static StackType_t s_log_stack[LOG_TASK_STACK];
static StaticTask_t s_log_task_buf;
static TaskHandle_t s_log_task;

static task_entry_t s_tasks[MAX_TASKS];
static uint8_t s_task_count;

static journal_state_name_fn s_state_name;

static const char *const REC_NAMES[] = {
    [REC_STATE]  = "STATE",
    [REC_BUTTON] = "BUTTON",
    [REC_LEAK]   = "LEAK",
    [REC_FAULT]  = "FAULT",
    [REC_SLEEP]  = "SLEEP",
    [REC_WAKE]   = "WAKE",
};
_Static_assert(sizeof(REC_NAMES) / sizeof(REC_NAMES[0]) == REC_COUNT, "name for each record type");

// ---------- helpers ----------

// ms since power-on; RTC clock keeps counting in deep sleep (esp_timer does not)
static int64_t now_ms(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

// true if the causes bitmap has any real wake-up source (not just "undefined" = reset/power-on)
static bool is_sleep_wakeup(uint32_t causes) {
    return (causes & ~BIT(ESP_SLEEP_WAKEUP_UNDEFINED)) != 0;
}

// causes = bitmap from esp_sleep_get_wakeup_causes(), bit n = esp_sleep_wakeup_cause_t n
static const char *wake_name(uint16_t causes) {
    if (!is_sleep_wakeup(causes))                 return "RESET/POWER-ON";
    if (causes & BIT(ESP_SLEEP_WAKEUP_EXT0))      return "EXT0 (button)";
    if (causes & BIT(ESP_SLEEP_WAKEUP_EXT1))      return "EXT1 (button)";
    if (causes & BIT(ESP_SLEEP_WAKEUP_GPIO))      return "GPIO (button)";
    if (causes & BIT(ESP_SLEEP_WAKEUP_TIMER))     return "TIMER";
    return "OTHER";
}

static const char *state_name(uint16_t s) {
    return s_state_name != NULL ? s_state_name(s) : "?";
}

static void format_time(int64_t ms, char *buf, size_t len) {
    snprintf(buf, len, "%" PRId64 ".%03" PRId64 " s", ms / 1000, ms % 1000);
}

static void format_record(const journal_rec_t *r, char *buf, size_t len) {
    char t[24];
    format_time(r->time_ms, t, sizeof t);
    const char *type = r->type < REC_COUNT ? REC_NAMES[r->type] : "?";

    switch (r->type) {
    case REC_STATE:
        snprintf(buf, len, "%12s  %-6s %s -> %s", t, type, state_name(r->a), state_name(r->b));
        break;
    case REC_BUTTON:
        snprintf(buf, len, "%12s  %-6s %s", t, type, r->a == 0 ? "SHORT" : "LONG");
        break;
    case REC_LEAK:
    case REC_FAULT:
        snprintf(buf, len, "%12s  %-6s mv=%u", t, type, (unsigned)r->a);
        break;
    case REC_WAKE:
        snprintf(buf, len, "%12s  %-6s %s", t, type, wake_name(r->a));
        break;
    case REC_SLEEP:
        snprintf(buf, len, "%12s  %-6s %s", t, type, r->a ? "timer only (button held)" : "timer + button");
        break;
    default:
        snprintf(buf, len, "%12s  %-6s", t, type);
        break;
    }
}

static void stats_lock(void)   { xSemaphoreTake(s_stats_lock, portMAX_DELAY); }
static void stats_unlock(void) { xSemaphoreGive(s_stats_lock); }

// log task and journal_prepare_sleep() both write -> under the lock
static void ring_add(const journal_rec_t *r) {
    stats_lock();
    s_persist.rec[s_persist.head] = *r;
    s_persist.head = (uint8_t)((s_persist.head + 1) % JOURNAL_SIZE);
    if (s_persist.count < JOURNAL_SIZE) {
        s_persist.count++;
    }
    stats_unlock();
}

// fill mv for LEAK/FAULT and store the record
static void store_record(journal_rec_t *r) {
    if (r->type == REC_LEAK || r->type == REC_FAULT) {
        stats_lock();
        r->a = s_persist.stats.last_mv;
        stats_unlock();
    }
    ring_add(r);
}

// take every pending leak from the counting semaphore
static void count_leaks(void) {
    while (xSemaphoreTake(s_leak_sem, 0) == pdTRUE) {
        stats_lock();
        s_persist.stats.leak_count++;
        s_persist.stats.last_leak_ms = now_ms();
        stats_unlock();
    }
}

static void print_report(void) {
    stats_t st;
    task_entry_t tasks[MAX_TASKS];
    uint8_t task_count;
    journal_rec_t recs[JOURNAL_SIZE];
    uint8_t rec_head, rec_count;

    // copy everything under the lock, print without it (printf is slow)
    stats_lock();
    st = s_persist.stats;
    task_count = s_task_count;
    memcpy(tasks, s_tasks, sizeof tasks);
    memcpy(recs, s_persist.rec, sizeof recs);
    rec_head = s_persist.head;
    rec_count = s_persist.count;
    stats_unlock();

    char line[96];
    char t[24];

    printf("\n========== REPORT ==========\n");
    format_time(now_ms(), t, sizeof t);
    printf("uptime since power-on: %s\n", t);

    printf("--- statistics ---\n");
    printf("boots: %" PRIu32 ", wakeups: %" PRIu32 ", leaks: %" PRIu32 "\n",
           st.boot_count, st.wake_count, st.leak_count);
    if (st.last_leak_ms < 0) {
        printf("last leak: never\n");
    } else {
        format_time(st.last_leak_ms, t, sizeof t);
        printf("last leak: %s\n", t);
    }
    printf("ADC last: %u mV, max: %u mV\n", (unsigned)st.last_mv, (unsigned)st.max_mv);

    printf("--- journal (%u of %d, oldest first) ---\n", (unsigned)rec_count, JOURNAL_SIZE);
    const uint8_t start = (uint8_t)((rec_head + JOURNAL_SIZE - rec_count) % JOURNAL_SIZE);
    for (uint8_t i = 0; i < rec_count; i++) {
        format_record(&recs[(start + i) % JOURNAL_SIZE], line, sizeof line);
        printf("%2u. %s\n", (unsigned)(i + 1), line);
    }

    printf("--- memory ---\n");
    printf("free heap: %" PRIu32 " B, min ever: %" PRIu32 " B\n",
           (uint32_t)esp_get_free_heap_size(), (uint32_t)esp_get_minimum_free_heap_size());

    printf("--- stack left (min ever) ---\n");
    for (uint8_t i = 0; i < task_count; i++) {
        if (tasks[i].handle != NULL) {
            printf("%-12s %5u B\n", tasks[i].name, (unsigned)uxTaskGetStackHighWaterMark(tasks[i].handle));
        }
    }
    printf("============================\n\n");
}

static void log_task(void *param) {
    (void)param;

    for (;;) {
        log_msg_t msg;
        const BaseType_t got = xQueueReceive(s_queue, &msg, pdMS_TO_TICKS(LOG_WAKE_MS));

        count_leaks();   // also runs on timeout: a leak is counted even if its record was dropped

        if (got != pdTRUE) {
            continue;
        }

        if (msg.kind == MSG_REPORT) {
            print_report();
            continue;
        }

        // MSG_RECORD
        store_record(&msg.rec);

        char line[96];
        format_record(&msg.rec, line, sizeof line);
        ESP_LOGI(TAG, "+ %s", line);
    }
}

// ---------- public ----------

esp_err_t journal_init(journal_state_name_fn state_name_fn) {
    if (s_queue != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_state_name = state_name_fn;

    // power was off (or data is garbage) -> start clean
    const esp_reset_reason_t rr = esp_reset_reason();
    if (s_persist.magic != PERSIST_MAGIC || rr == ESP_RST_POWERON || rr == ESP_RST_BROWNOUT) {
        memset(&s_persist, 0, sizeof s_persist);
        s_persist.magic = PERSIST_MAGIC;
        s_persist.stats.last_leak_ms = -1;
        ESP_LOGI(TAG, "Power-on: statistics and journal cleared");
    }

    const uint32_t causes = esp_sleep_get_wakeup_causes();   // bitmap, bit n = esp_sleep_wakeup_cause_t n
    if (is_sleep_wakeup(causes)) {
        s_persist.stats.wake_count++;
    } else {
        s_persist.stats.boot_count++;
    }

    s_stats_lock = xSemaphoreCreateMutexStatic(&s_stats_lock_buf);
    s_leak_sem = xSemaphoreCreateCountingStatic(LEAK_SEM_MAX, 0, &s_leak_sem_buf);
    s_queue = xQueueCreateStatic(LOG_QUEUE_LENGTH, sizeof(log_msg_t), s_queue_storage, &s_queue_struct);
    if (s_stats_lock == NULL || s_leak_sem == NULL || s_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    // TASK: after wake-up the first record is the wake reason
    const journal_rec_t wake = {.time_ms = now_ms(), .type = REC_WAKE, .a = (uint16_t)causes};
    ring_add(&wake);
    return ESP_OK;
}

esp_err_t journal_start(void) {
    if (s_queue == NULL) {
        return ESP_ERR_INVALID_STATE;    // journal_init first
    }
    if (s_log_task != NULL) {
        return ESP_ERR_INVALID_STATE;    // already started
    }
    s_log_task = xTaskCreateStaticPinnedToCore(log_task, "log_task", LOG_TASK_STACK, NULL,
                                               LOG_TASK_PRIORITY, s_log_stack, &s_log_task_buf, LOG_TASK_CORE);
    if (s_log_task == NULL) {
        return ESP_ERR_NO_MEM;
    }
    journal_register_task("log_task", s_log_task);
    return ESP_OK;
}

void journal_post(rec_type_t type, uint16_t a, uint16_t b) {
    const log_msg_t msg = {
        .kind = MSG_RECORD,
        .rec  = {.time_ms = now_ms(), .type = (uint8_t)type, .a = a, .b = b},
    };
    if (xQueueSend(s_queue, &msg, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Log queue full, record %s dropped", type < REC_COUNT ? REC_NAMES[type] : "?");
    }
}

void journal_leak(void) {
    if (xSemaphoreGive(s_leak_sem) != pdTRUE) {
        ESP_LOGW(TAG, "Leak semaphore full (%d pending)", LEAK_SEM_MAX);
    }
    journal_post(REC_LEAK, 0, 0);
}

void journal_set_mv(uint16_t mv) {
    stats_lock();
    s_persist.stats.last_mv = mv;
    if (mv > s_persist.stats.max_mv) {
        s_persist.stats.max_mv = mv;
    }
    stats_unlock();
}

void journal_reset_stats(void) {
    stats_lock();
    s_persist.stats.boot_count = 0;
    s_persist.stats.wake_count = 0;
    s_persist.stats.leak_count = 0;
    s_persist.stats.last_leak_ms = -1;
    s_persist.stats.last_mv = 0;
    s_persist.stats.max_mv = 0;
    stats_unlock();
    ESP_LOGI(TAG, "Statistics reset");
}

void journal_report(void) {
    const log_msg_t msg = {.kind = MSG_REPORT};
    if (xQueueSend(s_queue, &msg, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Log queue full, report dropped");
    }
}

void journal_prepare_sleep(uint16_t button_wake_off) {
    // records still in the queue would be lost in deep sleep -> store them now
    log_msg_t msg;
    while (xQueueReceive(s_queue, &msg, 0) == pdTRUE) {
        if (msg.kind == MSG_RECORD) {
            store_record(&msg.rec);
        }
    }
    count_leaks();

    const journal_rec_t sleep = {.time_ms = now_ms(), .type = REC_SLEEP, .a = button_wake_off};
    ring_add(&sleep);
}

void journal_register_task(const char *name, TaskHandle_t handle) {
    stats_lock();
    if (s_task_count < MAX_TASKS) {
        s_tasks[s_task_count].name = name;
        s_tasks[s_task_count].handle = handle;
        s_task_count++;
    }
    stats_unlock();
}
