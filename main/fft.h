/*
 * FFT modülü: ADXL345 bloklarının (2048 örnek, X/Y/Z) genlik spektrumu.
 *
 * Her eksen için: ortalama (DC) çıkarılır → Hann penceresi → 2048 noktalı
 * kompleks FFT (ESP-DSP, sanal kısım 0) → tek taraflı genlik spektrumu (mg).
 * Genlik düzeltmesi: |X[k]| × 2/N / 0.5 (Hann koherent kazancı 0.5); böylece
 * bin ortasındaki bir sinüsün tepe genliği doğrudan okunur. k = 0 ve k = N/2
 * için 2 yerine 1 kullanılır.
 *
 * Frekans ekseni ADXL modülünün ölçtüğü gerçek ODR ile hesaplanır
 * (df = ODR / N, ~1530 Hz → ~0.75 Hz). ODR henüz ölçülmediyse (açılıştan sonraki
 * ilk ~10 s) bloklar atlanır.
 *
 * Örnekleri toplanırken ADXL'de overrun olan bloklar (veri boşluğu) atlanır.
 *
 * İşleme core 0'da ayrı bir görevde yapılır ve adxl345_get_block'un TEK
 * tüketicisi bu görevdir (başka görev blok almamalı).
 *
 * Her geçerli blokta tek satır log: duty, RPM, f_rot, eksen başına en yüksek 3
 * tepe (frekans:genlik), 1X/2X/3X genlikleri (f_rot katlarında ±2 bin içindeki
 * maksimum), RMS (ortalama çıkarılmış, zaman domeni).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "adxl345.h"

#define FFT_N           2048                /* = ADXL345_BLOCK_LEN */
#define FFT_BINS        (FFT_N / 2 + 1)     /* tek taraflı: 0 .. N/2 */

typedef enum {
    FFT_AXIS_X = 0,     /* montajda dikey eksen */
    FFT_AXIS_Y,
    FFT_AXIS_Z,
    FFT_AXIS_COUNT
} fft_axis_t;

/* Bir bloğun tam sonucu (fft_get_result ile kopyalanır) */
typedef struct {
    float spec[FFT_AXIS_COUNT][FFT_BINS];   /* genlik, mg */
    float rms[FFT_AXIS_COUNT];              /* ortalama çıkarılmış RMS, mg */
    float df;                               /* Hz */
    float odr;                              /* ölçülen gerçek ODR, Hz */
    uint32_t seq;                           /* ADXL blok sıra numarası */
    int64_t t_start_us;                     /* bloğun ilk örneğinin okunma zamanı */
    uint32_t count;                         /* fft_get_count() değeri (bu sonuçla birlikte) */
} fft_result_t;

/* Ham blok kancası: FFT görevinde, alınan HER blok için (overrun'lu ve ODR
 * ölçülmeden gelenler dahil) blok serbest bırakılmadan önce çağrılır. Hızlı
 * olmalı (kopyala, dön). NULL ile kaldırılır. */
typedef void (*fft_raw_hook_t)(const adxl345_block_t *b, void *ctx);

/* ESP-DSP tablolarını ve Hann penceresini hazırlar, işleme görevini (core 0)
 * başlatır. adxl345_start'tan önce veya sonra çağrılabilir. */
esp_err_t fft_init(void);

/*
 * Son geçerli bloğun genlik spektrumu.
 *   genlik: FFT_BINS adet float (mg), genlik[k] frekansı k × df
 *   n:      bin sayısı (FFT_BINS)
 *   df:     bin aralığı (Hz), ölçülen gerçek ODR / FFT_N
 * Henüz spektrum yoksa veya eksen geçersizse false döner.
 *
 * Tampon iki kopyalıdır: dönen işaretçi, sonraki blok işlenip yayınlanana ve
 * onun da ardından gelen blok işlenmeye başlayana kadar (en az ~1 blok süresi,
 * ~1.3 s) değişmez. Daha uzun saklanacaksa kopyalanmalı.
 */
bool fft_get_spectrum(fft_axis_t eksen, float **genlik, int *n, float *df);

/* Açılıştan beri işlenip yayınlanan geçerli spektrum sayısı. Yeni bir spektrum
 * beklemek için: önce sayıyı al, artana kadar bekle. */
uint32_t fft_get_count(void);

/* Son yayınlanan sonucu kopyalar (~12 KB). Henüz yoksa false. Yeni bir sonuç
 * yayınlandığı anda (fft_get_count arttığında) çağrılırsa güvenlidir: yazıcı
 * bu tampona ancak bir sonraki blok yayınlandıktan sonra (~1.3 s) dokunur. */
bool fft_get_result(fft_result_t *out);

/* true: her blok için yazılan "FFT #..." INFO satırını sustur (tarama/darbe testi). */
void fft_set_quiet(bool quiet);

void fft_set_raw_hook(fft_raw_hook_t hook, void *ctx);

/* Geçersiz sayılıp atılan blok sayısı (açılıştan beri): bir eksende |v| >= 4095
 * (tam skala / aralık dışı, SPI bit hatası) veya ardışık fark > FFT_JUMP_MAX_LSB. */
#define FFT_JUMP_MAX_LSB    3000            /* ~11.7 g tek örnekte */
uint32_t fft_get_invalid_count(void);

/* f_rot'un h katında ± 2 bin içindeki maksimum genlik; f_rot <= 0 veya
 * aralık Nyquist dışındaysa -1. */
float fft_harmonic_amp(const float *m, float df, float f_rot, int h);
