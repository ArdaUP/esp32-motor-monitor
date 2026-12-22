/*
 * RPM ölçüm modülü: TCRT5000 D0 (LM393 çıkışı, modülde pull-up) → GPIO2, PCNT.
 *
 * - 3 kanatlı pervane sensörün önünden geçer: devir başına RPM_PULSES_PER_REV darbe.
 * - Sadece yükselen kenar sayılır (düşen kenar HOLD), glitch filtresi 1000 ns.
 * - Donanım sayacı ±RPM_PCNT_LIMIT'te taşar; accum_count + limit watch point'leri
 *   ile sürücü taşmayı yazılımda biriktirir, toplam sayım kesintisiz artar.
 * - RPM_SAMPLE_MS'de bir (esp_timer) sayaç ve esp_timer_get_time() okunur,
 *   halka tampona yazılır. RPM = Δsayım / Δt(gerçek) × 60, Δt tampondaki en eski
 *   ile en yeni örnek arası (RPM_WINDOW_INTERVALS × RPM_SAMPLE_MS ≈ 1 s).
 * - RPM_ZERO_TIMEOUT_MS boyunca yeni darbe yoksa RPM = 0.
 * - Makullük: hesaplanan RPM > RPM_MAX_VALID ise geçersiz sayılır, son geçerli
 *   değer korunur (LM393 yavaş geçişte sahte darbe üretebiliyor; motorun
 *   maks. hızı ~7900 RPM).
 *
 * Çözünürlük: 1 s pencerede ±1 sayım = ±60 / RPM_PULSES_PER_REV RPM (3 darbe → ±20 RPM).
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#define RPM_INPUT_GPIO          2
#define RPM_PULSES_PER_REV      3       /* 3 kanatlı pervane: devir başına 3 darbe */
#define RPM_GLITCH_NS           1000
#define RPM_PCNT_LIMIT          30000   /* donanım sayacı int16; bu değerde taşar */
#define RPM_SAMPLE_MS           250
#define RPM_WINDOW_INTERVALS    4       /* 4 × 250 ms = 1 s pencere (5 örnek tutulur) */
#define RPM_ZERO_TIMEOUT_MS     1000
#define RPM_MAX_VALID           10000.0f /* üstü sahte darbe sayılır */

/* PCNT birimini ve kanalını kurar, sayacı başlatır, örnekleme zamanlayıcısını açar. */
esp_err_t rpm_init(void);

/* Son pencereden hesaplanan devir/dakika. rpm_init öncesi 0. */
float rpm_get(void);

/* Son pencereden hesaplanan devir/saniye (Hz). */
float rpm_get_hz(void);

/* Açılıştan beri sayılan toplam darbe (taşmalar dahil). */
int32_t rpm_get_total_count(void);

/* Makullük kontrolüne takılıp atılan RPM hesaplaması sayısı. */
uint32_t rpm_get_invalid_count(void);
