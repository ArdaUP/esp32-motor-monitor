/*
 * ADXL345 sürücüsü: SPI2 (4 telli, mod 3, 2 MHz), 1600 Hz ODR, FULL_RES ±16 g,
 * FIFO stream modu + watermark kesmesi (INT1 → GPIO14).
 *
 * Örnekleme core 1'e sabitli yüksek öncelikli bir görevde yapılır. Örnekler
 * ADXL345_BLOCK_LEN örneklik bloklara (X, Y, Z ayrı) dolar; iki tampon
 * dönüşümlü kullanılır (double buffering), işleme tarafı bir bloğu işlerken
 * örnekleme diğer tampona devam eder.
 *
 * Kullanım:
 *   adxl345_start();
 *   while (1) {
 *       adxl345_block_t b;
 *       if (adxl345_get_block(&b, portMAX_DELAY)) {
 *           ... b.x / b.y / b.z ...
 *           adxl345_release_block(&b);   // tampon örneklemeye geri döner
 *       }
 *   }
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

/* Pinler (README bağlantı tablosu, SPI2 IOMUX pinleri) */
#define ADXL345_PIN_CS          10
#define ADXL345_PIN_MOSI        11
#define ADXL345_PIN_SCLK        12
#define ADXL345_PIN_MISO        13
#define ADXL345_PIN_INT1        14

#define ADXL345_SPI_HZ          2000000     /* 1600 Hz ODR için datasheet alt sınırı 2 MHz. 5 MHz'te motor
                                               çalışırken üst baytta tek bit hataları (bit 13-15) görüldü */
#define ADXL345_LSB_MAX         4095        /* FULL_RES 13 bit: -4096..4095 */
#define ADXL345_ODR_NOMINAL_HZ  1600.0f
#define ADXL345_G_PER_LSB       0.0039f     /* FULL_RES: her aralıkta 3.9 mg/LSB (tipik) */
#define ADXL345_FIFO_WATERMARK  16          /* 16 örnek = 10 ms @1600 Hz, 16 örnek pay kalır */
#define ADXL345_BLOCK_LEN       2048

typedef struct {
    const int16_t *x, *y, *z;   /* ham değerler (LSB), ADXL345_BLOCK_LEN adet */
    uint32_t seq;               /* blok sıra numarası (0'dan) */
    int64_t t_start_us;         /* ilk örneğin FIFO'dan okunduğu an (esp_timer_get_time);
                                   örnek FIFO gecikmesiyle (<= ~20 ms) daha önce üretilmiştir */
    uint32_t overruns;          /* bu bloğun örnekleri toplanırken görülen overrun sayısı;
                                   0 değilse blokta veri boşluğu var (FFT için geçersiz) */
    int buf_index;              /* adxl345_release_block için, dokunmayın */
} adxl345_block_t;

typedef struct {
    uint32_t overrun_count;     /* INT_SOURCE OVERRUN görülme sayısı (FIFO doldu → veri kaybı) */
    uint32_t dropped_blocks;    /* işleme tarafı yetişemediği için atılan blok sayısı */
    uint32_t int_timeouts;      /* beklenen watermark kesmesi gelmedi (yedek okuma yapıldı) */
    uint32_t total_samples;     /* açılıştan beri okunan örnek (~31 günde taşar) */
    float odr_measured_hz;      /* son 10 sn penceresinde ölçülen gerçek ODR, 0 = henüz yok */
    uint32_t odr_windows;       /* tamamlanan ölçüm penceresi sayısı */
} adxl345_stats_t;

/* Örnekleme görevini başlatır (core 1). SPI/sensör kurulumu görev içinde yapılır;
 * DEVID 0xE5 okunana kadar her saniye tekrar dener, bu sırada çağıran bloklanmaz. */
esp_err_t adxl345_start(void);

/* Dolu bir bloğu bekler. true: b geçerli, işi bitince adxl345_release_block çağrılmalı.
 * adxl345_start'tan önce çağrılırsa en fazla ~10 ms bekleyip false döner. */
bool adxl345_get_block(adxl345_block_t *b, TickType_t wait);

/* Bloğun tamponunu örnekleme görevine geri verir. */
void adxl345_release_block(const adxl345_block_t *b);

void adxl345_get_stats(adxl345_stats_t *out);
