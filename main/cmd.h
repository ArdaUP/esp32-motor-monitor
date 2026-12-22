/*
 * Seri komut modülü: UART0 (konsol, 921600 baud) üzerinden satır komutları.
 *
 *   SWEEP [bas son adim settle_ms blok]   varsayılan: 40 100 2.5 2000 3
 *   IMPACT                                darbe testi (motor kapalıyken)
 *   RAW duty blok                         ham blok dökümü (teşhis)
 *   STAT                                  #STAT: ADXL overrun/atılan blok, FFT geçersiz, UI sayaçları
 *   STOP                                  motoru durdur, işi iptal et
 *
 * Çıktı satırları '#' ile başlar (PC tarafı: tools/sweep_logger.py, tools/impact.py).
 * Komut okuyucu görevi STOP'u iş sürerken de işler; iş ayrı bir görevde koşar.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* UART0 sürücüsünü kurar (stdout sürücü üzerinden), komut ve iş görevlerini başlatır.
 * motor_init, rpm_init, fft_init ve adxl345_start'tan sonra çağrılmalı. */
esp_err_t cmd_init(void);

/* Tarama veya darbe testi sürüyor mu (buton kontrolü bu sırada devre dışı). */
bool cmd_is_busy(void);

/* STOP ile aynı: iş iptal bayrağı + motor_stop + "#STOPPED[,who]". Her görevden
 * çağrılabilir (K0 acil dur giriş görevinden çağırır). */
void cmd_abort(const char *who);

/* Varsayılan SWEEP (40 100 2.5 2000 3) işini başlatır (UI). Meşgulse
 * ESP_ERR_INVALID_STATE. Çıktı seri komutla başlatılanla aynıdır. */
esp_err_t cmd_start_sweep_default(void);

typedef struct {
    bool busy;          /* herhangi bir iş */
    bool sweep;         /* tarama sürüyor */
    bool impact;        /* darbe testi sürüyor */
    int step;           /* tarama: mevcut kademe (0..), -1 = kalkış/hazırlık */
    int nsteps;
    float duty;         /* mevcut kademe duty'si */
} cmd_progress_t;

void cmd_get_progress(cmd_progress_t *p);

/* Son taramanın kademe özetleri: #DONE ile biten tarama ya da kademe hatasıyla
 * (#ERR, geçerli blok yok) yarıda kalan tarama (partial = true, o ana kadarki
 * kademeler) yayınlanır. STOP/K0/UI ile iptal önceki sonucu değiştirmez.
 * id her yeni sonuçta artar (0 = hiç yok). */
#define CMD_SWEEP_MAX_STEPS 200
typedef struct {
    uint32_t id;
    int n;
    int n_planned;                      /* taramanın toplam kademe sayısı */
    bool partial;                       /* #ERR ile yarıda kaldı */
    float duty[CMD_SWEEP_MAX_STEPS];
    float rpm[CMD_SWEEP_MAX_STEPS];     /* kademe ortalaması */
    float x1[CMD_SWEEP_MAX_STEPS];      /* X1X, mg (3 blok güç ort.), < 0 = yok */
    float z1[CMD_SWEEP_MAX_STEPS];
} cmd_sweep_result_t;

/* Son sonucun id'si (ucuz; değişti mi diye bakmak için). */
uint32_t cmd_sweep_result_id(void);

/* Son sonucu kopyalar; sonuç yoksa false. */
bool cmd_get_sweep_result(cmd_sweep_result_t *out);
