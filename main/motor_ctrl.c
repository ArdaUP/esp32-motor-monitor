/*
 * Motor kontrol modülü - bkz. motor_ctrl.h
 *
 * Rampa ve zaman aşımı esp_timer ile yapılır (FreeRTOS tick'i 10 ms, rampa
 * adımı 5 ms). Paylaşılan durum bir mutex ile korunur; motor_stop rampa
 * geri çağrısıyla yarışsa bile ramp_active bayrağı sayesinde stop'tan sonra
 * rampa değeri yazılamaz.
 */
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"
#include "motor_ctrl.h"

#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_TIMER          LEDC_TIMER_0
#define LEDC_CHANNEL        LEDC_CHANNEL_0
#define LEDC_SRC_CLK_HZ     80000000UL      /* APB saati (LEDC_USE_APB_CLK) */
#define RAMP_STEP_US        5000            /* rampa güncelleme periyodu */

static const char *TAG = "motor_ctrl";

static SemaphoreHandle_t s_lock;
static esp_timer_handle_t s_ramp_timer;
static esp_timer_handle_t s_timeout_timer;

static uint32_t s_res_bits;
static uint32_t s_max_duty;         /* %100'e karşılık gelen ham duty (2^res) */
static uint32_t s_cur_raw;          /* donanıma yazılmış son ham duty */
static int s_target_pct;
static uint32_t s_timeout_ms = MOTOR_TIMEOUT_MS;
static int64_t s_change_us;         /* son hedef değişikliği */
static int64_t s_deadline_us;       /* otomatik durma anı (motor çalışırken) */

static bool s_ramp_active;
static uint32_t s_ramp_from, s_ramp_to;
static int64_t s_ramp_start_us;

static void apply_raw(uint32_t raw)
{
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, raw);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
    s_cur_raw = raw;
}

static void stop_internal(const char *reason)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ramp_active = false;
    apply_raw(0);                       /* önce çıkışı kes */
    esp_timer_stop(s_ramp_timer);       /* çalışmıyorsa hata döner, önemsiz */
    esp_timer_stop(s_timeout_timer);
    s_target_pct = 0;
    s_change_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "Duty: %%0 (%s)", reason);
}

static void ramp_cb(void *arg)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_ramp_active) {
        int64_t elapsed = esp_timer_get_time() - s_ramp_start_us;
        uint32_t raw;
        if (elapsed >= (int64_t)MOTOR_RAMP_MS * 1000) {
            raw = s_ramp_to;
            s_ramp_active = false;
            esp_timer_stop(s_ramp_timer);
        } else {
            raw = s_ramp_from +
                  (uint32_t)(((int64_t)(s_ramp_to - s_ramp_from) * elapsed) /
                             ((int64_t)MOTOR_RAMP_MS * 1000));
        }
        apply_raw(raw);
    }
    xSemaphoreGive(s_lock);
}

static void timeout_cb(void *arg)
{
    ESP_LOGW(TAG, "Zaman asimi: motor %lu ms ayni duty'de kaldi", (unsigned long)s_timeout_ms);
    stop_internal("zaman asimi");
}

esp_err_t motor_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_lock, ESP_ERR_NO_MEM, TAG, "mutex");

    s_res_bits = ledc_find_suitable_duty_resolution(LEDC_SRC_CLK_HZ, MOTOR_PWM_FREQ_HZ);
    ESP_RETURN_ON_FALSE(s_res_bits > 0, ESP_ERR_INVALID_ARG, TAG, "cozunurluk bulunamadi");
    s_max_duty = 1UL << s_res_bits;

    const ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_MODE,
        .duty_resolution = (ledc_timer_bit_t)s_res_bits,
        .timer_num = LEDC_TIMER,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_USE_APB_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tcfg), TAG, "ledc_timer_config");

    const ledc_channel_config_t ccfg = {
        .gpio_num = MOTOR_PWM_GPIO,
        .speed_mode = LEDC_MODE,
        .channel = LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ccfg), TAG, "ledc_channel_config");
    s_cur_raw = 0;

    /* Kapı doğrudan GPIO'dan sürülüyor: anahtarlama kenarları için en güçlü sürüş. */
    gpio_set_drive_capability(MOTOR_PWM_GPIO, GPIO_DRIVE_CAP_3);

    const esp_timer_create_args_t ramp_args = { .callback = ramp_cb, .name = "motor_ramp" };
    ESP_RETURN_ON_ERROR(esp_timer_create(&ramp_args, &s_ramp_timer), TAG, "ramp timer");
    const esp_timer_create_args_t to_args = { .callback = timeout_cb, .name = "motor_timeout" };
    ESP_RETURN_ON_ERROR(esp_timer_create(&to_args, &s_timeout_timer), TAG, "timeout timer");

    ESP_LOGI(TAG, "LEDC hazir: GPIO%d, %lu Hz (istenen %d), %lu bit cozunurluk, duty 0",
             MOTOR_PWM_GPIO, (unsigned long)ledc_get_freq(LEDC_MODE, LEDC_TIMER),
             MOTOR_PWM_FREQ_HZ, (unsigned long)s_res_bits);
    return ESP_OK;
}

esp_err_t motor_set_duty(int percent)
{
    return motor_set_duty_f((float)percent);
}

esp_err_t motor_set_duty_f(float percent)
{
    if (!(percent > 0.0f)) {                /* NaN dahil */
        stop_internal("istek");
        return ESP_OK;
    }
    if (percent > 100.0f) percent = 100.0f;

    uint32_t new_raw = (uint32_t)lroundf(percent * (float)s_max_duty / 100.0f);
    bool ramping;
    uint32_t to_ms;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_timer_stop(s_ramp_timer);
    if (new_raw <= s_cur_raw) {
        /* Azalış: anında */
        s_ramp_active = false;
        apply_raw(new_raw);
        ramping = false;
    } else {
        /* Artış: mevcut değerden MOTOR_RAMP_MS içinde doğrusal rampa */
        s_ramp_from = s_cur_raw;
        s_ramp_to = new_raw;
        s_ramp_start_us = esp_timer_get_time();
        s_ramp_active = true;
        esp_timer_start_periodic(s_ramp_timer, RAMP_STEP_US);
        ramping = true;
    }
    /* Zaman aşımını her değişiklikte yeniden başlat */
    to_ms = s_timeout_ms;
    esp_timer_stop(s_timeout_timer);
    esp_timer_start_once(s_timeout_timer, (uint64_t)to_ms * 1000);
    s_change_us = esp_timer_get_time();
    s_deadline_us = s_change_us + (int64_t)to_ms * 1000;
    s_target_pct = (int)lroundf(percent);
    if (s_target_pct == 0) s_target_pct = 1;   /* çalışıyor: 0 "kapalı" demek */
    xSemaphoreGive(s_lock);

    if (ramping) {
        ESP_LOGI(TAG, "Duty: %%%.1f (%d ms rampa, %lu ms sonra otomatik durur)",
                 percent, MOTOR_RAMP_MS, (unsigned long)to_ms);
    } else {
        ESP_LOGI(TAG, "Duty: %%%.1f (aninda, %lu ms sonra otomatik durur)",
                 percent, (unsigned long)to_ms);
    }
    return ESP_OK;
}

void motor_set_timeout_ms(uint32_t ms)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_timeout_ms = (ms == 0) ? MOTOR_TIMEOUT_MS : ms;
    if (s_target_pct != 0) {
        esp_timer_stop(s_timeout_timer);
        esp_timer_start_once(s_timeout_timer, (uint64_t)s_timeout_ms * 1000);
        s_deadline_us = esp_timer_get_time() + (int64_t)s_timeout_ms * 1000;
    }
    xSemaphoreGive(s_lock);
}

void motor_stop(void)
{
    stop_internal("stop");
}

int motor_get_target_percent(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int p = s_target_pct;
    xSemaphoreGive(s_lock);
    return p;
}

int64_t motor_get_change_us(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t t = s_change_us;
    xSemaphoreGive(s_lock);
    return t;
}

uint32_t motor_get_remaining_ms(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t left = (s_target_pct != 0) ? s_deadline_us - esp_timer_get_time() : 0;
    xSemaphoreGive(s_lock);
    return left > 0 ? (uint32_t)(left / 1000) : 0;
}
