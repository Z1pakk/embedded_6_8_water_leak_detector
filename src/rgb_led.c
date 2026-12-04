#include "rgb_led.h"

#include "freertos/task.h"

#define RGB_SPEED_MODE LEDC_LOW_SPEED_MODE
#define RGB_TIMER      LEDC_TIMER_0
#define RGB_RES        LEDC_TIMER_8_BIT   // duty 0..255
#define RGB_FREQ_HZ    5000

#define RGB_TASK_STACK_SIZE UINT32_C(2048)
#define RGB_TASK_PRIORITY   ((UBaseType_t)3)
#define RGB_TASK_CORE       1
#define RGB_TASK_DELAY_MS   UINT16_C(20)

static StackType_t s_rgb_stack[RGB_TASK_STACK_SIZE];
static StaticTask_t s_rgb_task_buffer;
static TaskHandle_t s_rgb_task;          // NULL = not created yet

// Guards the fields shared between the API (caller's task) and the LED task:
// color, half_period, restart, shown. Kept very short: only copies, never LEDC calls.
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

// raw write to LEDC, no mode logic
static esp_err_t write_color(const rgb_led_t *led, rgb_color_t c) {
    const uint8_t duty[3] = {c.r, c.g, c.b};

    for (int i = 0; i < 3; i++) {
        esp_err_t err = ledc_set_duty(RGB_SPEED_MODE, led->ch[i], duty[i]);
        if (err == ESP_OK) {
            err = ledc_update_duty(RGB_SPEED_MODE, led->ch[i]);
        }
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

static bool color_eq(rgb_color_t a, rgb_color_t b) {
    return a.r == b.r && a.g == b.g && a.b == b.b;
}

static void rgb_led_update(rgb_led_t *led) {
    const TickType_t now = xTaskGetTickCount();

    // 0. take a consistent copy of the wanted state (3-byte color can't be read half-written)
    portENTER_CRITICAL(&s_lock);
    const rgb_color_t color = led->color;
    const TickType_t half_period = led->half_period;
    const bool restart = led->restart;
    led->restart = false;
    const rgb_color_t shown = led->shown;
    portEXIT_CRITICAL(&s_lock);

    // 1. blink phase (lit, last_flip: task only, no lock)
    if (restart) {
        led->lit = true;
        led->last_flip = now;
    } else if (half_period == 0) {
        led->lit = true;                                  // hold
    } else if (now - led->last_flip >= half_period) {     // safe on tick overflow
        led->last_flip = now;
        led->lit = !led->lit;
    }

    // 2. what should LED show
    const rgb_color_t want = led->lit ? color : RGB_OFF;

    // 3. write only on change (LEDC call outside the critical section)
    if (!color_eq(want, shown)) {
        if (write_color(led, want) == ESP_OK) {           // on fail, retry next tick
            portENTER_CRITICAL(&s_lock);
            led->shown = want;
            portEXIT_CRITICAL(&s_lock);
        }
    }
}

static void rgb_led_task(void *param) {
    rgb_led_t *led = param;
    TickType_t last_time = xTaskGetTickCount();

    for (;;) {
        rgb_led_update(led);
        vTaskDelayUntil(&last_time, pdMS_TO_TICKS(RGB_TASK_DELAY_MS));
    }
}

esp_err_t rgb_led_init(rgb_led_t *led, gpio_num_t r, gpio_num_t g, gpio_num_t b) {
    if (led == NULL ||
        !GPIO_IS_VALID_OUTPUT_GPIO(r) ||
        !GPIO_IS_VALID_OUTPUT_GPIO(g) ||
        !GPIO_IS_VALID_OUTPUT_GPIO(b))
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_rgb_task != NULL) {
        return ESP_ERR_INVALID_STATE;    // only one LED supported
    }

    led->color = RGB_OFF;
    led->half_period = 0;
    led->restart = false;
    led->lit = true;
    led->last_flip = 0;
    led->shown = RGB_OFF;                // LEDC duty starts 0

    const ledc_timer_config_t timer_conf = {
        .speed_mode      = RGB_SPEED_MODE,
        .timer_num       = RGB_TIMER,
        .duty_resolution = RGB_RES,
        .freq_hz         = RGB_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_conf);
    if (err != ESP_OK) {
        return err;
    }

    const gpio_num_t pins[3] = {r, g, b};
    for (int i = 0; i < 3; i++) {
        led->ch[i] = (ledc_channel_t)(LEDC_CHANNEL_0 + i);

        const ledc_channel_config_t ch_conf = {
            .gpio_num   = pins[i],
            .speed_mode = RGB_SPEED_MODE,
            .channel    = led->ch[i],
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = RGB_TIMER,
            .duty       = 0,          // start OFF
            .hpoint     = 0,
        };
        err = ledc_channel_config(&ch_conf);
        if (err != ESP_OK) {
            return err;
        }
    }

    s_rgb_task = xTaskCreateStaticPinnedToCore(rgb_led_task, "rgb_led", RGB_TASK_STACK_SIZE,
                                               led, RGB_TASK_PRIORITY,
                                               s_rgb_stack, &s_rgb_task_buffer, RGB_TASK_CORE);
    if (s_rgb_task == NULL) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

// API only stores wanted state; the internal task applies it to LEDC.

esp_err_t rgb_led_sleep(rgb_led_t *led) {
    portENTER_CRITICAL(&s_lock);
    led->color = RGB_OFF;
    led->half_period = 0;
    led->restart = false;
    portEXIT_CRITICAL(&s_lock);

    for (int i = 0; i < 3; i++) {
        esp_err_t err = ledc_stop(RGB_SPEED_MODE, led->ch[i], 0);   // output idles LOW = off
        if (err != ESP_OK) {
            return err;
        }
    }

    portENTER_CRITICAL(&s_lock);
    led->shown = RGB_OFF;    // task sees want == shown -> no more LEDC writes
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}

TaskHandle_t rgb_led_task_handle(void) {
    return s_rgb_task;
}

esp_err_t rgb_led_set(rgb_led_t *led, rgb_color_t c) {
    portENTER_CRITICAL(&s_lock);
    led->color = c;
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}

esp_err_t rgb_led_blink(rgb_led_t *led, uint32_t period_ms) {
    const TickType_t half = pdMS_TO_TICKS(period_ms / 2);
    portENTER_CRITICAL(&s_lock);
    led->half_period = (half == 0) ? 1 : half;   // too fast for tick rate
    led->restart = true;                         // start lit, fresh phase
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}

esp_err_t rgb_led_hold(rgb_led_t *led) {
    portENTER_CRITICAL(&s_lock);
    led->half_period = 0;
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}
