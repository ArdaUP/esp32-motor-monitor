/*
 * FFT modülü - bkz. fft.h
 *
 * Görev akışı (core 0):
 *   adxl345_get_block → (overrun/ODR kontrolü) → her eksen: DC çıkar + RMS,
 *   Hann, FFT, genlik → blok serbest bırakılır → tepeler + 1X/2X/3X → yayınla
 *   → tek satır log.
 *
 * Blok ~1.3 s'de bir gelir; 3 × 2048 noktalı FFT ESP32-S3'te birkaç ms sürer,
 * blok tamponu bu süre boyunca tutulur (örnekleme diğer tampona devam eder).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_dsp.h"
#include "adxl345.h"
#include "motor_ctrl.h"
#include "rpm.h"
#include "fft.h"

_Static_assert(FFT_N == ADXL345_BLOCK_LEN, "FFT_N ADXL blok boyuna esit olmali");

#define TASK_PRIO           5
#define TASK_CORE           0
#define TASK_STACK          6144

#define HANN_GAIN           0.5f    /* Hann koherent kazancı (ortalama) */
#define PEAK_COUNT          3
#define PEAK_MIN_BIN        3       /* DC ve Hann ana lobunun kalıntısını atla (~2.2 Hz) */
#define HARM_COUNT          3       /* 1X, 2X, 3X */
#define HARM_SEARCH_BINS    2       /* f_rot katı ± 2 bin */
#define LINE_LEN            640

static const char *TAG = "fft";

typedef struct {
    float f, a;                     /* Hz, mg */
} peak_t;


/* ESP32-S3 optimize FFT'si 16 bayt hizalı veri ister */
static float s_cplx[FFT_N * 2] __attribute__((aligned(16)));
static float s_win[FFT_N] __attribute__((aligned(16)));

static fft_result_t s_res[2];
static portMUX_TYPE s_pub_mux = portMUX_INITIALIZER_UNLOCKED;
static int s_pub = -1;              /* yayınlanmış tampon, -1 = henüz yok */
static uint32_t s_count;
static volatile uint32_t s_invalid;     /* geçersiz (atılan) blok */
static TaskHandle_t s_task;
static volatile bool s_quiet;
static portMUX_TYPE s_hook_mux = portMUX_INITIALIZER_UNLOCKED;
static fft_raw_hook_t s_hook;
static void *s_hook_ctx;

/* ---------- Hesap ---------- */

/* Blok geçerlilik kontrolü: tam skala / aralık dışı örnek veya mantıksız büyük
 * ardışık fark. Bozuksa eksen, indeks ve değeri döndürür. */
static bool block_valid(const int16_t *const src[FFT_AXIS_COUNT], int *ax, int *idx, int *val)
{
    for (int a = 0; a < FFT_AXIS_COUNT; a++) {
        const int16_t *v = src[a];
        int prev = v[0];
        for (int i = 0; i < FFT_N; i++) {
            int x = v[i];
            int d = x - prev;
            if (x >= ADXL345_LSB_MAX || x <= -ADXL345_LSB_MAX ||
                d > FFT_JUMP_MAX_LSB || d < -FFT_JUMP_MAX_LSB) {
                *ax = a; *idx = i; *val = x;
                return false;
            }
            prev = x;
        }
    }
    return true;
}

/* Ham LSB → DC'si çıkarılmış, pencerelenmiş, mg cinsinden kompleks girdi.
 * Dönüş: ortalama çıkarılmış RMS (mg, pencere öncesi). */
static float prepare_axis(const int16_t *v)
{
    int32_t sum = 0;                /* 2048 × 4096 sığar */
    for (int i = 0; i < FFT_N; i++) {
        sum += v[i];
    }
    const float mean = (float)sum / FFT_N;
    const float mg = ADXL345_G_PER_LSB * 1000.0f;

    float sq = 0.0f;
    for (int i = 0; i < FFT_N; i++) {
        float d = ((float)v[i] - mean) * mg;
        sq += d * d;
        s_cplx[2 * i] = d * s_win[i];
        s_cplx[2 * i + 1] = 0.0f;
    }
    return sqrtf(sq / FFT_N);
}

static void fft_magnitude(float *out)
{
    dsps_fft2r_fc32(s_cplx, FFT_N);
    dsps_bit_rev_fc32(s_cplx, FFT_N);

    const float k_mid = 2.0f / FFT_N / HANN_GAIN;     /* tek taraflı */
    const float k_end = 1.0f / FFT_N / HANN_GAIN;     /* DC ve Nyquist */
    for (int k = 0; k < FFT_BINS; k++) {
        float re = s_cplx[2 * k];
        float im = s_cplx[2 * k + 1];
        float s = (k == 0 || k == FFT_N / 2) ? k_end : k_mid;
        out[k] = sqrtf(re * re + im * im) * s;
    }
}

/* Yerel maksimumlar arasından en büyük PEAK_COUNT tanesi (azalan sırada).
 * Bulunamayanlar a = 0. */
static void find_peaks(const float *m, float df, peak_t *p)
{
    for (int i = 0; i < PEAK_COUNT; i++) {
        p[i].f = 0.0f;
        p[i].a = 0.0f;
    }
    for (int k = PEAK_MIN_BIN; k < FFT_BINS - 1; k++) {
        float a = m[k];
        if (a <= m[k - 1] || a < m[k + 1] || a <= p[PEAK_COUNT - 1].a) {
            continue;
        }
        int j = PEAK_COUNT - 1;
        while (j > 0 && p[j - 1].a < a) {
            p[j] = p[j - 1];
            j--;
        }
        p[j].f = k * df;
        p[j].a = a;
    }
}

/* f_rot'un h katında ± HARM_SEARCH_BINS içindeki maksimum; aralık dışıysa -1 */
float fft_harmonic_amp(const float *m, float df, float f_rot, int h)
{
    if (f_rot <= 0.0f || df <= 0.0f) {
        return -1.0f;
    }
    int c = (int)lroundf(h * f_rot / df);
    if (c > FFT_BINS - 1) {
        return -1.0f;                       /* Nyquist üstü */
    }
    int lo = c - HARM_SEARCH_BINS;
    int hi = c + HARM_SEARCH_BINS;
    if (lo < 1) lo = 1;
    if (hi > FFT_BINS - 1) hi = FFT_BINS - 1;
    if (lo > hi) {
        return -1.0f;
    }
    float best = 0.0f;
    for (int k = lo; k <= hi; k++) {
        if (m[k] > best) best = m[k];
    }
    return best;
}

/* ---------- Görev ---------- */

static void fft_task(void *arg)
{
    static char line[LINE_LEN];
    bool odr_wait_logged = false;

    while (true) {
        adxl345_block_t b;
        if (!adxl345_get_block(&b, portMAX_DELAY)) {
            continue;
        }

        portENTER_CRITICAL(&s_hook_mux);
        fft_raw_hook_t hook = s_hook;
        void *hook_ctx = s_hook_ctx;
        portEXIT_CRITICAL(&s_hook_mux);
        if (hook) {
            hook(&b, hook_ctx);
        }

        if (b.overruns != 0) {
            adxl345_release_block(&b);
            ESP_LOGW(TAG, "Blok %lu atlandi: %lu overrun (veri boslugu)",
                     (unsigned long)b.seq, (unsigned long)b.overruns);
            continue;
        }

        adxl345_stats_t st;
        adxl345_get_stats(&st);
        if (st.odr_measured_hz <= 0.0f) {
            adxl345_release_block(&b);
            if (!odr_wait_logged) {
                ESP_LOGI(TAG, "Gercek ODR henuz olculmedi (10 s pencere), bloklar atlaniyor");
                odr_wait_logged = true;
            }
            continue;
        }
        const float odr = st.odr_measured_hz;
        const float df = odr / FFT_N;

        /* Yayınlanmamış tampona yaz */
        portENTER_CRITICAL(&s_pub_mux);
        int w = (s_pub == 0) ? 1 : 0;
        portEXIT_CRITICAL(&s_pub_mux);
        fft_result_t *r = &s_res[w];

        const int16_t *src[FFT_AXIS_COUNT] = { b.x, b.y, b.z };
        int bad_ax, bad_i, bad_v;
        if (!block_valid(src, &bad_ax, &bad_i, &bad_v)) {
            const int prev = bad_i > 0 ? src[bad_ax][bad_i - 1] : 0;
            adxl345_release_block(&b);
            s_invalid++;
            /* Seyrek: quiet modda da yazılır (log.txt'de kalsın) */
            ESP_LOGW(TAG, "Blok %lu gecersiz: %c[%d] = %d (onceki %d)", (unsigned long)b.seq,
                     "XYZ"[bad_ax], bad_i, bad_v, prev);
            continue;
        }
        float rms[FFT_AXIS_COUNT];
        for (int a = 0; a < FFT_AXIS_COUNT; a++) {
            rms[a] = prepare_axis(src[a]);
            fft_magnitude(r->spec[a]);
            r->rms[a] = rms[a];
        }
        const uint32_t seq = b.seq;
        r->seq = seq;
        r->t_start_us = b.t_start_us;
        adxl345_release_block(&b);
        r->df = df;
        r->odr = odr;

        portENTER_CRITICAL(&s_pub_mux);
        r->count = s_count + 1;
        s_pub = w;
        s_count++;
        portEXIT_CRITICAL(&s_pub_mux);

        if (s_quiet) {
            continue;
        }

        /* RPM ve duty blok bittiği anın değeri (blok ~1.3 s'yi kapsar) */
        const int duty = motor_get_target_percent();
        const float rpm = rpm_get();
        const float f_rot = rpm / 60.0f;

        int len = snprintf(line, sizeof(line),
                           "FFT #%lu duty %d%% RPM %.0f f_rot %.2f Hz odr %.1f df %.3f",
                           (unsigned long)seq, duty, rpm, f_rot, odr, df);
        static const char axis_name[FFT_AXIS_COUNT] = { 'X', 'Y', 'Z' };
        for (int a = 0; a < FFT_AXIS_COUNT && len < (int)sizeof(line); a++) {
            peak_t p[PEAK_COUNT];
            find_peaks(r->spec[a], df, p);
            len += snprintf(line + len, sizeof(line) - len, " | %c tepe", axis_name[a]);
            for (int i = 0; i < PEAK_COUNT && len < (int)sizeof(line); i++) {
                len += snprintf(line + len, sizeof(line) - len, " %.1f:%.1f", p[i].f, p[i].a);
            }
            for (int h = 1; h <= HARM_COUNT && len < (int)sizeof(line); h++) {
                float ha = fft_harmonic_amp(r->spec[a], df, f_rot, h);
                if (ha < 0.0f) {
                    len += snprintf(line + len, sizeof(line) - len, " %dX -", h);
                } else {
                    len += snprintf(line + len, sizeof(line) - len, " %dX %.1f", h, ha);
                }
            }
            if (len < (int)sizeof(line)) {
                len += snprintf(line + len, sizeof(line) - len, " rms %.1f", rms[a]);
            }
        }
        ESP_LOGI(TAG, "%s", line);
    }
}

/* ---------- Genel API ---------- */

esp_err_t fft_init(void)
{
    if (s_task) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE);
    ESP_RETURN_ON_ERROR(err, TAG, "dsps_fft2r_init_fc32 (max %d)", CONFIG_DSP_MAX_FFT_SIZE);
    dsps_wind_hann_f32(s_win, FFT_N);

    if (xTaskCreatePinnedToCore(fft_task, "fft", TASK_STACK, NULL,
                                TASK_PRIO, &s_task, TASK_CORE) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "Hazir: N=%d, Hann, tek tarafli genlik (mg), core %d", FFT_N, TASK_CORE);
    return ESP_OK;
}

bool fft_get_spectrum(fft_axis_t eksen, float **genlik, int *n, float *df)
{
    if ((int)eksen < 0 || eksen >= FFT_AXIS_COUNT) {
        return false;
    }
    portENTER_CRITICAL(&s_pub_mux);
    int p = s_pub;
    portEXIT_CRITICAL(&s_pub_mux);
    if (p < 0) {
        return false;
    }
    if (genlik) *genlik = s_res[p].spec[eksen];
    if (n) *n = FFT_BINS;
    if (df) *df = s_res[p].df;
    return true;
}

uint32_t fft_get_count(void)
{
    portENTER_CRITICAL(&s_pub_mux);
    uint32_t c = s_count;
    portEXIT_CRITICAL(&s_pub_mux);
    return c;
}

bool fft_get_result(fft_result_t *out)
{
    portENTER_CRITICAL(&s_pub_mux);
    int p = s_pub;
    portEXIT_CRITICAL(&s_pub_mux);
    if (p < 0 || out == NULL) {
        return false;
    }
    memcpy(out, &s_res[p], sizeof(*out));
    return true;
}

uint32_t fft_get_invalid_count(void)
{
    return s_invalid;
}

void fft_set_quiet(bool quiet)
{
    s_quiet = quiet;
}

void fft_set_raw_hook(fft_raw_hook_t hook, void *ctx)
{
    portENTER_CRITICAL(&s_hook_mux);
    s_hook = hook;
    s_hook_ctx = ctx;
    portEXIT_CRITICAL(&s_hook_mux);
}
