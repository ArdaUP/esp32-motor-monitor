/*
 * Kullanıcı girişi: EC11 encoder (PCNT, dörtlü kod çözme), PUSH ve K0 butonları.
 *
 * - Encoder: PCNT birimi, iki kanal (A kenarı / B seviyesi ve tersi), glitch
 *   filtresi. Kontak sıçraması dörtlü kod çözmede +1/−1 olarak birbirini
 *   götürür; bir tık = ENC_COUNTS_PER_DETENT sayım.
 * - PUSH (GPIO8), K0 (GPIO9): kartta pull-up, basınca LOW. 10 ms'de bir okunur,
 *   BTN_DEBOUNCE_MS boyunca kararlı kalan seviye kabul edilir.
 * - K0 = ACİL DUR: giriş görevi basma kenarında DOĞRUDAN cmd_abort() çağırır
 *   (iş iptali + motor_stop), UI görevini beklemez.
 * - Olaylar kuyruğa yazılır, UI görevi ui_input_get ile okur.
 */
#pragma once

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

#define ENC_PIN_A               4
#define ENC_PIN_B               5
#define ENC_PIN_PUSH            8
#define BTN_PIN_K0              9

#define ENC_COUNTS_PER_DETENT   4       /* 7 Aralık testi: tık konumu A1B1, tık başına 4 sayım (A0B0 ara geçiş) */
#define ENC_DIR                 1       /* yön ters ise -1 */
#define ENC_GLITCH_NS           10000   /* S3 maks. 1023 tick @80 MHz ≈ 12.8 µs */
#define BTN_DEBOUNCE_MS         30

typedef enum {
    UI_EV_ROT,          /* val: +n saat yönü / −n */
    UI_EV_PUSH,
    UI_EV_K0,           /* acil dur zaten uygulandı */
} ui_ev_type_t;

typedef struct {
    ui_ev_type_t type;
    int val;
} ui_ev_t;

/* PCNT birimi, buton GPIO'ları ve giriş görevi (core 1). */
esp_err_t ui_input_init(void);

/* Olay bekler; zaman aşımında false. */
bool ui_input_get(ui_ev_t *ev, TickType_t wait);

/* Teşhis: ham pin seviyeleri ve encoder ham sayacı. */
void ui_input_get_raw(int *a, int *b, int *push, int *k0, int *enc_count);
