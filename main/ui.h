/*
 * TFT + encoder arayüzü (3 sayfa: PANO, FFT, KONTROL) ve canlı dengesizlik göstergesi.
 *
 * Görev core 1'de düşük öncelikte (UI_TASK_PRIO) çalışır; FFT sonucunu
 * fft_get_count / fft_get_result ile okur (adxl345_get_block'a dokunmaz).
 * Motor ve tarama komutları motor_ctrl / cmd API'si üzerinden verilir.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define UI_TASK_PRIO        2
#define UI_TASK_CORE        1

/* DURUM göstergesi (sunum gösterimi için seçildi, bkz. README) */
#define UI_UNBAL_RATIO      8.0f    /* max(X1X/refX, Z1X/refZ) > 8 (18 dB) → DENGESİZ; gösterim verisine bakılarak seçildi (README) */
#define UI_SETTLE_MS        2000    /* duty değişikliğinden sonra bu süre içinde başlayan bloklar karar vermez */
#define UI_VOTE_N           3       /* son 3 bloğun çoğunluğu */
#define UI_SWEEP_END        90.0f   /* UI'dan başlatılan taramanın son duty'si (seri SWEEP: 100) */
/* RPM makullüğü / FFT yedeği (tools/rpm_check.py ile aynı) */
#define UI_FFT_WIN1         0.25f   /* 1X arama: beklenen f_rot ±%25 */
#define UI_FFT_WIN6         0.03f   /* 6X doğrulama: 6·f ±%3 */
#define UI_FFT_NB6          0.15f   /* 6X komşuluk (medyan): 6·f ±%15 */
#define UI_FFT_6X_RATIO     4.0f    /* 6X tepe gücü ≥ 4 × komşuluk medyanı */
#define UI_FFT_STRONG       4.0f    /* uyuşmazlık kuralı: FFT 1X > 4 × sağlam zarf */
#define UI_FFT_MISMATCH     0.10f   /* uyuşmazlık kuralı: |FFT/TCRT − 1| > %10 */
#define UI_RPM_DROP_FRAC    0.15f   /* taramada duty artarken RPM son geçerli kademeden >%15 düşerse kademe "RPM geçersiz" */

typedef struct {
    uint32_t frames;        /* UI döngü sayısı */
    uint32_t lcd_pixels;    /* gönderilen toplam piksel */
    uint32_t lcd_busy_ms;   /* çizimde geçen toplam süre */
    uint32_t max_loop_ms;   /* en uzun tek döngü */
} ui_stats_t;

/* LCD, giriş ve UI görevini başlatır. LCD kurulamazsa hata döner, sistemin
 * geri kalanı (ölçüm, seri komutlar) etkilenmez. */
esp_err_t ui_init(void);

void ui_get_stats(ui_stats_t *out);

/* Duty için beklenen RPM aralığı (sağlam + dengesiz taramalar, ±%20); tablo dışı: false */
bool ui_rpm_range(float duty, float *lo, float *hi, float *mid);

/* Teşhis: UI görevi ekranı sırayla kırmızı/yeşil/mavi doldurur (her biri 2 s),
 * sonra sayfayı yeniden çizer. */
void ui_request_lcd_test(void);
