/*
 * Kullanıcı girişi - bkz. ui_input.h
 */
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include "esp_check.h"
#include "cmd.h"
#include "ui_input.h"

#define TASK_PRIO       3           /* UI görevinin üstünde, ADXL'in çok altında */
#define TASK_CORE       1
#define TASK_STACK      3072
#define POLL_MS         10
#define ENC_LIMIT       10000

static const char *TAG = "ui_input";

static pcnt_unit_handle_t s_enc;
static QueueHandle_t s_q;

typedef struct {
    int pin;
    int stable;         /* 1 = bırakılmış */
    int last_raw;
    int stable_ms;
} btn_t;

/* Basma kenarında true */
static bool btn_poll(btn_t *b)
{
    int raw = gpio_get_level(b->pin);
    if (raw != b->last_raw) {
        b->last_raw = raw;
        b->stable_ms = 0;
        return false;
    }
    if (raw == b->stable) return false;
    b->stable_ms += POLL_MS;
    if (b->stable_ms < BTN_DEBOUNCE_MS) return false;
    b->stable = raw;
    return raw == 0;
}

static void post(ui_ev_type_t t, int v)
{
    ui_ev_t ev = { .type = t, .val = v };
    xQueueSend(s_q, &ev, 0);            /* doluysa olay düşer; UI zaten geride */
}

static void input_task(void *arg)
{
    btn_t push = { .pin = ENC_PIN_PUSH };
    btn_t k0 = { .pin = BTN_PIN_K0 };
    push.stable = push.last_raw = gpio_get_level(ENC_PIN_PUSH);
    k0.stable = k0.last_raw = gpio_get_level(BTN_PIN_K0);

    int base = 0;
    pcnt_unit_get_count(s_enc, &base);

    TickType_t wake = xTaskGetTickCount();
    while (true) {
        if (btn_poll(&k0)) {
            cmd_abort("K0");            /* ACİL DUR: önce motoru kes */
            post(UI_EV_K0, 0);
        }
        if (btn_poll(&push)) {
            post(UI_EV_PUSH, 0);
        }

        int cnt = 0;
        if (pcnt_unit_get_count(s_enc, &cnt) == ESP_OK) {
            int d = cnt - base;
            int steps = d / ENC_COUNTS_PER_DETENT;      /* sıfıra doğru keser */
            if (steps != 0) {
                base += steps * ENC_COUNTS_PER_DETENT;
                post(UI_EV_ROT, steps * ENC_DIR);
            }
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));
    }
}

bool ui_input_get(ui_ev_t *ev, TickType_t wait)
{
    return s_q && xQueueReceive(s_q, ev, wait) == pdTRUE;
}

esp_err_t ui_input_init(void)
{
    const gpio_config_t btn = {
        .pin_bit_mask = (1ULL << ENC_PIN_PUSH) | (1ULL << BTN_PIN_K0),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,       /* kartta da var; zararsız */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&btn), TAG, "buton gpio");

    const pcnt_unit_config_t ucfg = {
        .low_limit = -ENC_LIMIT,
        .high_limit = ENC_LIMIT,
        .flags.accum_count = 1,
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&ucfg, &s_enc), TAG, "pcnt unit");
    const pcnt_glitch_filter_config_t fcfg = { .max_glitch_ns = ENC_GLITCH_NS };
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(s_enc, &fcfg), TAG, "glitch");

    const pcnt_chan_config_t a_cfg = { .edge_gpio_num = ENC_PIN_A, .level_gpio_num = ENC_PIN_B };
    const pcnt_chan_config_t b_cfg = { .edge_gpio_num = ENC_PIN_B, .level_gpio_num = ENC_PIN_A };
    pcnt_channel_handle_t ca, cb;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_enc, &a_cfg, &ca), TAG, "kanal A");
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_enc, &b_cfg, &cb), TAG, "kanal B");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(ca, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_INCREASE), TAG, "A kenar");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(ca, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "A seviye");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(cb, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_DECREASE), TAG, "B kenar");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(cb, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "B seviye");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(s_enc, ENC_LIMIT), TAG, "watch +");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(s_enc, -ENC_LIMIT), TAG, "watch -");
    ESP_RETURN_ON_ERROR(pcnt_unit_enable(s_enc), TAG, "enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(s_enc), TAG, "clear");
    ESP_RETURN_ON_ERROR(pcnt_unit_start(s_enc), TAG, "start");
    /* PCNT kanal kurulumu pinleri giriş yapar; kartta pull-up var, dahiliyi de aç */
    gpio_pullup_en(ENC_PIN_A);
    gpio_pullup_en(ENC_PIN_B);

    s_q = xQueueCreate(16, sizeof(ui_ev_t));
    ESP_RETURN_ON_FALSE(s_q, ESP_ERR_NO_MEM, TAG, "kuyruk");
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(input_task, "ui_input", TASK_STACK, NULL,
                                                TASK_PRIO, NULL, TASK_CORE) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "gorev");
    ESP_LOGI(TAG, "Encoder A%d B%d (PCNT), PUSH %d, K0 %d (acil dur)",
             ENC_PIN_A, ENC_PIN_B, ENC_PIN_PUSH, BTN_PIN_K0);
    return ESP_OK;
}

void ui_input_get_raw(int *a, int *b, int *push, int *k0, int *enc_count)
{
    *a = gpio_get_level(ENC_PIN_A);
    *b = gpio_get_level(ENC_PIN_B);
    *push = gpio_get_level(ENC_PIN_PUSH);
    *k0 = gpio_get_level(BTN_PIN_K0);
    *enc_count = 0;
    if (s_enc) pcnt_unit_get_count(s_enc, enc_count);
}
