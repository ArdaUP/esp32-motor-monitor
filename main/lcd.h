/*
 * ST7789 TFT (2.4", 320x240 yatay) - esp_lcd sürücüsü, SPI3, kendi 8x16 fontu.
 *
 * Çerçeve tamponu yok: her çizim dahili RAM'deki tek bir DMA tamponunda
 * şerit şerit hazırlanır ve esp_lcd_panel_draw_bitmap ile gönderilir; her
 * şeritten sonra aktarımın bitmesi beklenir (tampon yeniden yazılmadan önce).
 * Bu yüzden tüm lcd_* çağrıları TEK bir görevden (UI görevi) yapılmalıdır.
 *
 * Renkler normal RGB565 verilir; panelin beklediği bayt sırasına modül çevirir.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Pinler (README bağlantı tablosu) */
#define LCD_PIN_SCLK        6
#define LCD_PIN_MOSI        7
#define LCD_PIN_CS          15
#define LCD_PIN_DC          16
#define LCD_PIN_RST         17
#define LCD_PIN_BLK         18

#define LCD_SPI_HZ          (20 * 1000 * 1000)
#define LCD_W               320
#define LCD_H               240

/* Panel yönü / renk ayarları: donanım testinde doğrulanacak */
#define LCD_SWAP_XY         1
#define LCD_MIRROR_X        1
#define LCD_MIRROR_Y        0
#define LCD_INVERT          0       /* 7 Aralık testi: 1 iken renkler tersti (camgöbeği/mor/sarı) */
#define LCD_BL_ON_LEVEL     1       /* BLK → Q1: HIGH = açık (tahmin, testte doğrula) */

#define RGB565(r, g, b)     ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

#define C_BLACK     RGB565(0, 0, 0)
#define C_WHITE     RGB565(255, 255, 255)
#define C_GRAY      RGB565(130, 130, 130)
#define C_DGRAY     RGB565(45, 45, 45)
#define C_RED       RGB565(220, 30, 30)
#define C_GREEN     RGB565(20, 170, 60)
#define C_BLUE      RGB565(20, 60, 160)
#define C_NAVY      RGB565(10, 25, 70)
#define C_YELLOW    RGB565(255, 220, 0)
#define C_CYAN      RGB565(0, 210, 230)
#define C_MAGENTA   RGB565(230, 60, 230)
#define C_ORANGE    RGB565(255, 140, 0)

typedef enum { LCD_ALIGN_LEFT, LCD_ALIGN_RIGHT, LCD_ALIGN_CENTER } lcd_align_t;

/* Satır şeridi çizici: buf'a rows × w piksel (RGB565, normal sıra) yazar;
 * y0 bölgenin üstüne göre ilk satır. */
typedef void (*lcd_render_fn)(void *ctx, uint16_t *buf, int y0, int rows, int w);

/* SPI3 + panel kurulumu, ekranı siyaha boyar, arka ışığı açar. */
esp_err_t lcd_init(void);

/* Arka ışık pinini doğrudan sürer (teşhis; herhangi bir görevden çağrılabilir). */
void lcd_set_backlight_level(int level);

void lcd_fill(int x, int y, int w, int h, uint16_t color);

/* Bölgeyi şeritler halinde render ile doldurur. */
void lcd_render(int x, int y, int w, int h, lcd_render_fn fn, void *ctx);

/* UTF-8 metin (ASCII + Türkçe harfler, —, °, ±), ölçek 1..4 (8x16 × ölçek).
 * nchars > 0 ise alan nchars karakter genişliğindedir, metin hizalanır ve
 * kalan kısım bg ile doldurulur (titreşimsiz güncelleme). nchars = 0: metin kadar. */
void lcd_text(int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale,
              int nchars, lcd_align_t align);

/* UTF-8 dizgedeki glif sayısı */
int lcd_strlen(const char *s);

/* Toplam gönderilen piksel ve çizimde geçen süre (teşhis) */
void lcd_get_stats(uint32_t *pixels, uint32_t *busy_ms);
