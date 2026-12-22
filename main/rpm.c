/*
 * RPM ölçüm modülü - bkz. rpm.h
 *
 * Örnekleme esp_timer ile yapılır (FreeRTOS tick'i 10 ms). Paylaşılan durum
 * (halka tampon, hesaplanan RPM) bir mutex ile korunur. Toplam sayım doğrudan
 * PCNT sürücüsünden okunur (pcnt_unit_get_count accum değerini içerir).
 */
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"
#include "rpm.h"

#define RING_LEN    (RPM_WINDOW_INTERVALS + 1)

static const char *TAG = "rpm";

typedef struct {
    int32_t count;
    int64_t t_us;
} rpm_sample_t;

static SemaphoreHandle_t s_lock;
static pcnt_unit_handle_t s_unit;
static esp_timer_handle_t s_sample_timer;

static rpm_sample_t s_ring[RING_LEN];
static int s_head;                  /* bir sonraki yazılacak indeks */
static int s_filled;                /* tampondaki geçerli örnek sayısı */
static int32_t s_last_count;
static int64_t s_last_change_us;    /* sayımın son değiştiği örnek zamanı */
static float s_rpm;
static uint32_t s_invalid;          /* RPM_MAX_VALID üstü atılan hesaplama sayısı */

static int32_t read_count(void)
{
    int v = 0;
    pcnt_unit_get_count(s_unit, &v);
    return (int32_t)v;
}

static void sample_cb(void *arg)
{
    int32_t count = read_count();
    int64_t now = esp_timer_get_time();

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ring[s_head].count = count;
    s_ring[s_head].t_us = now;
    int newest = s_head;
    s_head = (s_head + 1) % RING_LEN;
    if (s_filled < RING_LEN) {
        s_filled++;
    }

    if (count != s_last_count) {
        s_last_count = count;
        s_last_change_us = now;
    }

    float rpm = 0.0f;   /* darbe yoksa 0 geçerli bir sonuçtur */
    if (now - s_last_change_us < (int64_t)RPM_ZERO_TIMEOUT_MS * 1000 && s_filled >= 2) {
        /* En eski örnek: tampon doluysa s_head'in gösterdiği yer */
        int oldest = (s_filled == RING_LEN) ? s_head : 0;
        int32_t dcount = (int32_t)((uint32_t)s_ring[newest].count - (uint32_t)s_ring[oldest].count);
        int64_t dt_us = s_ring[newest].t_us - s_ring[oldest].t_us;
        if (dt_us > 0 && dcount > 0) {
            rpm = (float)dcount * 60.0e6f / ((float)dt_us * RPM_PULSES_PER_REV);
        }
    }
    if (rpm > RPM_MAX_VALID) {
        s_invalid++;        /* sahte darbe: son geçerli değeri koru */
    } else {
        s_rpm = rpm;
    }
    xSemaphoreGive(s_lock);
}

esp_err_t rpm_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_lock, ESP_ERR_NO_MEM, TAG, "mutex");

    const pcnt_unit_config_t ucfg = {
        .low_limit = -RPM_PCNT_LIMIT,
        .high_limit = RPM_PCNT_LIMIT,
        .flags.accum_count = 1,
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&ucfg, &s_unit), TAG, "pcnt_new_unit");

    const pcnt_glitch_filter_config_t fcfg = { .max_glitch_ns = RPM_GLITCH_NS };
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(s_unit, &fcfg), TAG, "glitch filtresi");

    const pcnt_chan_config_t ccfg = {
        .edge_gpio_num = RPM_INPUT_GPIO,
        .level_gpio_num = -1,
    };
    pcnt_channel_handle_t chan;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_unit, &ccfg, &chan), TAG, "pcnt_new_channel");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_HOLD),
                        TAG, "kenar aksiyonu");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_KEEP),
                        TAG, "seviye aksiyonu");

    /* Taşma biriktirme limitlerdeki watch point olaylarıyla yapılır */
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(s_unit, RPM_PCNT_LIMIT), TAG, "watch +lim");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(s_unit, -RPM_PCNT_LIMIT), TAG, "watch -lim");

    ESP_RETURN_ON_ERROR(pcnt_unit_enable(s_unit), TAG, "pcnt_unit_enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(s_unit), TAG, "pcnt_unit_clear_count");
    ESP_RETURN_ON_ERROR(pcnt_unit_start(s_unit), TAG, "pcnt_unit_start");

    s_last_count = 0;
    s_last_change_us = esp_timer_get_time() - (int64_t)RPM_ZERO_TIMEOUT_MS * 1000;
    s_filled = 0;
    s_head = 0;
    s_rpm = 0.0f;
    s_invalid = 0;

    const esp_timer_create_args_t targs = { .callback = sample_cb, .name = "rpm_sample" };
    ESP_RETURN_ON_ERROR(esp_timer_create(&targs, &s_sample_timer), TAG, "sample timer");
    sample_cb(NULL);    /* t=0 örneği */
    ESP_RETURN_ON_ERROR(esp_timer_start_periodic(s_sample_timer, (uint64_t)RPM_SAMPLE_MS * 1000),
                        TAG, "sample timer start");

    ESP_LOGI(TAG, "PCNT hazir: GPIO%d yukselen kenar, glitch %d ns, %d darbe/devir, pencere %d ms",
             RPM_INPUT_GPIO, RPM_GLITCH_NS, RPM_PULSES_PER_REV,
             RPM_WINDOW_INTERVALS * RPM_SAMPLE_MS);
    return ESP_OK;
}

float rpm_get(void)
{
    if (!s_lock) {
        return 0.0f;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    float r = s_rpm;
    xSemaphoreGive(s_lock);
    return r;
}

float rpm_get_hz(void)
{
    return rpm_get() / 60.0f;
}

int32_t rpm_get_total_count(void)
{
    if (!s_unit) {
        return 0;
    }
    return read_count();
}

uint32_t rpm_get_invalid_count(void)
{
    if (!s_lock) {
        return 0;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t n = s_invalid;
    xSemaphoreGive(s_lock);
    return n;
}
