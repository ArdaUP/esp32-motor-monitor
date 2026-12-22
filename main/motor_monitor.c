/*
 * Motor PWM hız kontrol testi (LR7843 kapısı doğrudan GPIO1, 20 kHz LEDC)
 *
 * - GPIO0 (BOOT butonu): her basış duty'i 0 → 20 → 40 → 60 → 80 → 100 → 0 sırasıyla değiştirir.
 * - Duty artışı 800 ms rampa ile, azalış ve stop anında (motor_ctrl modülü).
 * - Motor 0'dan farklı bir duty'de 30 sn kalırsa otomatik durur (motor_ctrl modülü).
 *
 * Not: GPIO0 bir strapping pinidir; burada sadece açılıştan sonra buton girişi
 * olarak okunuyor (kart üzerindeki BOOT butonu), başka bir şey bağlanmamalı.
 *
 * Titreşim: ADXL345 örnekleme (core 1) + FFT modülü (core 0). FFT her geçerli
 * blokta (~1.3 s) tek satır yazar; ADXL ve RPM'in periyodik test logları kapalı.
 *
 * Seri komutlar (cmd modülü, UART0 921600): SWEEP, IMPACT, RAW, STAT, STOP.
 * TFT + encoder arayüzü (ui modülü): PANO / FFT / KONTROL sayfaları, K0 acil dur.
 */
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "motor_ctrl.h"
#include "adxl345.h"
#include "rpm.h"
#include "fft.h"
#include "cmd.h"
#include "ui.h"

#define BUTTON_GPIO         GPIO_NUM_0
#define DUTY_STEP_PCT       20
#define POLL_PERIOD_MS      10      /* buton örnekleme periyodu */
#define DEBOUNCE_MS         50      /* bu süre boyunca kararlı kalmalı */

static const char *TAG = "motor_test";

void app_main(void)
{
    /* === GÜVENLİK: İLK İŞ motor pinini LOW yap === */
    gpio_set_level(MOTOR_PWM_GPIO, 0);          /* çıkış latch'ini önce 0'a yaz */
    const gpio_config_t motor_cfg = {
        .pin_bit_mask = 1ULL << MOTOR_PWM_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&motor_cfg);
    gpio_set_level(MOTOR_PWM_GPIO, 0);          /* çıkış etkinken tekrar LOW */

    /* LEDC 20 kHz, duty 0 ile kurulur */
    if (motor_init() != ESP_OK) {
        gpio_set_level(MOTOR_PWM_GPIO, 0);
        ESP_LOGE(TAG, "motor_init basarisiz, motor devre disi");
        return;
    }

    /* BOOT butonu: giriş, dahili pull-up, basınca LOW */
    const gpio_config_t btn_cfg = {
        .pin_bit_mask = 1ULL << BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn_cfg);

    ESP_LOGI(TAG, "Hazir. BOOT: duty 0-20-40-60-80-100-0 (rampa %d ms, zaman asimi %d sn)",
             MOTOR_RAMP_MS, MOTOR_TIMEOUT_MS / 1000);

    /* RPM (PCNT, GPIO2). Başarısız olursa sadece RPM yok; motor/buton çalışır. */
    if (rpm_init() != ESP_OK) {
        ESP_LOGE(TAG, "rpm_init basarisiz");
    }

    /* ADXL345 örnekleme (core 1) ve FFT (core 0). Sensör yoksa örnekleme
     * görevi DEVID'i tekrar dener; motor/buton etkilenmez. */
    if (fft_init() != ESP_OK) {
        ESP_LOGE(TAG, "fft_init basarisiz");
    }
    if (adxl345_start() != ESP_OK) {
        ESP_LOGE(TAG, "adxl345_start basarisiz");
    }

    /* Seri komutlar (SWEEP / IMPACT / STOP), UART0 921600 */
    if (cmd_init() != ESP_OK) {
        ESP_LOGE(TAG, "cmd_init basarisiz");
    }

    /* TFT + encoder arayüzü (core 1, düşük öncelik). K0 = acil dur.
     * Başarısız olursa ölçüm ve seri komutlar etkilenmez. */
    if (ui_init() != ESP_OK) {
        ESP_LOGE(TAG, "ui_init basarisiz");
    }

    int stable_level = gpio_get_level(BUTTON_GPIO); /* 1 = bırakılmış */
    int last_raw = stable_level;
    int stable_ms = 0;

    while (true) {
        /* --- Debounce: ham seviye DEBOUNCE_MS boyunca değişmezse kabul et --- */
        int raw = gpio_get_level(BUTTON_GPIO);
        if (raw != last_raw) {
            last_raw = raw;
            stable_ms = 0;
        } else if (raw != stable_level) {
            stable_ms += POLL_PERIOD_MS;
            if (stable_ms >= DEBOUNCE_MS) {
                stable_level = raw;
                if (stable_level == 0 && !cmd_is_busy()) {   /* basma kenarı; tarama/darbe testinde yok sayılır */
                    /* Sıradaki adım mevcut hedeften hesaplanır; zaman aşımıyla
                     * durduysa hedef 0 olduğundan tekrar 20'den başlar. */
                    int next = motor_get_target_percent() + DUTY_STEP_PCT;
                    if (next > 100) {
                        motor_stop();
                    } else {
                        motor_set_duty(next);
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_PERIOD_MS));
    }
}
