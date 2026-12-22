/*
 * ST7789 TFT sürücüsü - bkz. lcd.h
 *
 * SPI3 (GPIO matrisi), DMA otomatik kanal, SPI kesmesi core 1'de (UI görevi
 * ile aynı çekirdek; FFT görevi core 0'da). ADXL345 SPI2'de ayrı bir host'ta
 * olduğundan veri yolu kilidi paylaşılmaz.
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_heap_caps.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"
#include "font8x16.h"
#include "lcd.h"

#define LCD_HOST            SPI3_HOST
#define BUF_PIX             (LCD_W * 24)        /* 15 KB dahili DMA tamponu */
#define TEXT_MAX            48                  /* bir çağrıda en fazla glif */
#define DONE_TIMEOUT_MS     200

static const char *TAG = "lcd";

static esp_lcd_panel_handle_t s_panel;
static uint16_t *s_buf;
static SemaphoreHandle_t s_done;
static uint32_t s_pixels;
static int64_t s_busy_us;

static bool IRAM_ATTR on_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *e, void *ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_done, &woken);
    return woken == pdTRUE;
}

/* Tampondaki n pikseli panelin bayt sırasına çevirip gönderir, bitmesini bekler. */
static void flush(int x, int y, int w, int h)
{
    const int n = w * h;
    for (int i = 0; i < n; i++) {
        uint16_t c = s_buf[i];
        s_buf[i] = (uint16_t)((c >> 8) | (c << 8));
    }
    esp_lcd_panel_draw_bitmap(s_panel, x, y, x + w, y + h, s_buf);
    if (xSemaphoreTake(s_done, pdMS_TO_TICKS(DONE_TIMEOUT_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "aktarim zaman asimi");
    }
    s_pixels += n;
}

void lcd_render(int x, int y, int w, int h, lcd_render_fn fn, void *ctx)
{
    if (!s_panel || w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    if (w <= 0 || h <= 0) return;

    const int64_t t0 = esp_timer_get_time();
    const int rows_per = BUF_PIX / w;
    for (int r = 0; r < h; r += rows_per) {
        int rows = (h - r < rows_per) ? h - r : rows_per;
        fn(ctx, s_buf, r, rows, w);
        flush(x, y + r, w, rows);
    }
    s_busy_us += esp_timer_get_time() - t0;
}

static void fill_fn(void *ctx, uint16_t *buf, int y0, int rows, int w)
{
    const uint16_t c = *(const uint16_t *)ctx;
    for (int i = 0; i < rows * w; i++) buf[i] = c;
}

void lcd_fill(int x, int y, int w, int h, uint16_t color)
{
    lcd_render(x, y, w, h, fill_fn, &color);
}

/* ---------- Metin ---------- */

static int glyph_index(uint32_t cp)
{
    if (cp >= FONT_ASCII_FIRST && cp <= FONT_ASCII_LAST) return (int)(cp - FONT_ASCII_FIRST);
    for (int i = 0; i < FONT_EXTRA_COUNT; i++) {
        if (font_extra_cp[i] == cp) return FONT_ASCII_LAST - FONT_ASCII_FIRST + 1 + i;
    }
    return '?' - FONT_ASCII_FIRST;
}

/* UTF-8 → glif indeksleri; dönüş: glif sayısı */
static int decode(const char *s, uint8_t *idx, int max)
{
    int n = 0;
    const uint8_t *p = (const uint8_t *)s;
    while (*p && n < max) {
        uint32_t cp;
        if (p[0] < 0x80) {
            cp = *p++;
        } else if ((p[0] & 0xE0) == 0xC0 && p[1]) {
            cp = ((p[0] & 0x1F) << 6) | (p[1] & 0x3F);
            p += 2;
        } else if ((p[0] & 0xF0) == 0xE0 && p[1] && p[2]) {
            cp = ((p[0] & 0x0F) << 12) | ((p[1] & 0x3F) << 6) | (p[2] & 0x3F);
            p += 3;
        } else {
            cp = '?';
            p++;
            while ((*p & 0xC0) == 0x80) p++;
        }
        idx[n++] = (uint8_t)glyph_index(cp);
    }
    return n;
}

int lcd_strlen(const char *s)
{
    uint8_t idx[TEXT_MAX];
    return decode(s, idx, TEXT_MAX);
}

typedef struct {
    uint8_t idx[TEXT_MAX];
    int n;              /* toplam hücre (boşluk dolgusu dahil) */
    int scale;
    uint16_t fg, bg;
} text_ctx_t;

static void text_fn(void *vctx, uint16_t *buf, int y0, int rows, int w)
{
    const text_ctx_t *t = vctx;
    const int cw = FONT_W * t->scale;
    for (int r = 0; r < rows; r++) {
        const int fy = (y0 + r) / t->scale;
        uint16_t *line = buf + r * w;
        for (int c = 0; c < t->n; c++) {
            const uint8_t bits = font8x16[t->idx[c]][fy];
            uint16_t *px = line + c * cw;
            for (int b = 0; b < FONT_W; b++) {
                const uint16_t col = (bits & (0x80 >> b)) ? t->fg : t->bg;
                for (int k = 0; k < t->scale; k++) *px++ = col;
            }
        }
    }
}

void lcd_text(int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale,
              int nchars, lcd_align_t align)
{
    static text_ctx_t t;            /* sadece UI görevi kullanır */
    if (scale < 1) scale = 1;
    if (scale > 4) scale = 4;
    uint8_t g[TEXT_MAX];
    int n = decode(s, g, TEXT_MAX);
    int cells = (nchars > 0) ? nchars : n;
    if (cells > TEXT_MAX) cells = TEXT_MAX;
    if (x < 0 || x >= LCD_W) return;
    if (x + cells * FONT_W * scale > LCD_W) cells = (LCD_W - x) / (FONT_W * scale);   /* sağ kenarda kırp */
    if (cells <= 0) return;
    if (n > cells) n = cells;

    int pad = cells - n, lead = 0;
    if (align == LCD_ALIGN_RIGHT) lead = pad;
    else if (align == LCD_ALIGN_CENTER) lead = pad / 2;
    const uint8_t space = ' ' - FONT_ASCII_FIRST;
    for (int i = 0; i < cells; i++) {
        int j = i - lead;
        t.idx[i] = (j >= 0 && j < n) ? g[j] : space;
    }
    t.n = cells;
    t.scale = scale;
    t.fg = fg;
    t.bg = bg;
    lcd_render(x, y, cells * FONT_W * scale, FONT_H * scale, text_fn, &t);
}

void lcd_get_stats(uint32_t *pixels, uint32_t *busy_ms)
{
    if (pixels) *pixels = s_pixels;
    if (busy_ms) *busy_ms = (uint32_t)(s_busy_us / 1000);
}

/* ---------- Kurulum ---------- */

esp_err_t lcd_init(void)
{
    /* Arka ışık kurulum bitene kadar kapalı (çöp görüntü görünmesin) */
    const gpio_config_t bl = {
        .pin_bit_mask = 1ULL << LCD_PIN_BLK,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_set_level(LCD_PIN_BLK, !LCD_BL_ON_LEVEL);
    ESP_RETURN_ON_ERROR(gpio_config(&bl), TAG, "BLK");
    gpio_set_level(LCD_PIN_BLK, !LCD_BL_ON_LEVEL);

    s_done = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_done, ESP_ERR_NO_MEM, TAG, "semafor");
    s_buf = heap_caps_malloc(BUF_PIX * sizeof(uint16_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    ESP_RETURN_ON_FALSE(s_buf, ESP_ERR_NO_MEM, TAG, "DMA tamponu");

    const spi_bus_config_t bus = {
        .sclk_io_num = LCD_PIN_SCLK,
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = BUF_PIX * sizeof(uint16_t),
        .isr_cpu_id = ESP_INTR_CPU_AFFINITY_1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "spi bus");

    esp_lcd_panel_io_handle_t io;
    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = LCD_PIN_CS,
        .dc_gpio_num = LCD_PIN_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_SPI_HZ,
        .trans_queue_depth = 4,
        .on_color_trans_done = on_done,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io),
                        TAG, "panel io");

    const esp_lcd_panel_dev_config_t dev = {
        .reset_gpio_num = LCD_PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7789(io, &dev, &s_panel), TAG, "st7789");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "init");
    esp_lcd_panel_invert_color(s_panel, LCD_INVERT);
    esp_lcd_panel_swap_xy(s_panel, LCD_SWAP_XY);
    esp_lcd_panel_mirror(s_panel, LCD_MIRROR_X, LCD_MIRROR_Y);

    lcd_fill(0, 0, LCD_W, LCD_H, C_BLACK);
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "disp on");
    gpio_set_level(LCD_PIN_BLK, LCD_BL_ON_LEVEL);

    ESP_LOGI(TAG, "ST7789 hazir: SPI3 %d MHz, %dx%d, tampon %d piksel",
             LCD_SPI_HZ / 1000000, LCD_W, LCD_H, BUF_PIX);
    return ESP_OK;
}

void lcd_set_backlight_level(int level)
{
    gpio_set_level(LCD_PIN_BLK, level ? 1 : 0);
}
