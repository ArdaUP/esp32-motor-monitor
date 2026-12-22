/*
 * Seri komut modülü - bkz. cmd.h
 *
 * Görevler:
 *   cmd_rx  : UART0'dan satır okur. STOP → iptal bayrağı + motor_stop (iş sürerken de).
 *             SWEEP/IMPACT → iş kuyruğuna (iş sürüyorsa "#ERR,mesgul").
 *   cmd_job : taramayı veya darbe testini koşar.
 *
 * Tarama (SWEEP), her kademe için:
 *   duty ayarla → settle_ms bekle → başlangıcı (t_start_us) bekleme bitişinden
 *   önce olan blokları at → N geçerli blok topla (fft_get_count ile yeni sonucu
 *   bekle, fft_get_result ile kopyala) → güç ortalaması sqrt(mean(A^2)),
 *   RMS için sqrt(mean(rms^2)) → RPM: bekleme sonrasından son bloğa kadar
 *   250 ms'de bir rpm_get() örneği, ortalama ve standart sapma.
 *   Çıktı: #STEP satırı + eksen başına #SPEC satırı (bin 0..1023).
 *   Bozuk veri ağı: FFT geçersiz blokları (tam skala/aralık dışı, ardışık fark
 *   > FFT_JUMP_MAX_LSB) hiç yayınlamaz (nbad). Toplanan bloklarda bir eksenin
 *   RMS'i diğer blokların medyanının 3 katını aşarsa blok atılır, yerine yenisi
 *   alınır (nout). Havuz 2×blok+4; dolarsa eldekilerle #WARN, hiç yoksa #ERR.
 *
 * Güvenlik:
 *   - Tarama motor_ctrl'ün 30 sn sınırını adım bütçesine (settle + (2×blok+6) ×
 *     1.6 s + 10 s) uzatır; zaman aşımı hiç kapanmaz, her duty değişikliğinde
 *     yeniden kurulur. İş bitince/iptalde varsayılana döner.
 *   - Her kademenin blok toplama süresi sınırlı; aşılırsa tarama iptal, motor durur.
 *   - Darbe testi motor çalışıyorsa başlamaz.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_check.h"
#include "sdkconfig.h"
#include "adxl345.h"
#include "motor_ctrl.h"
#include "rpm.h"
#include "fft.h"
#include "cmd.h"
#include "ui.h"
#include "ui_input.h"
#include "lcd.h"

#define UART_NUM            CONFIG_ESP_CONSOLE_UART_NUM
#define RX_BUF              512
#define CMD_LINE_MAX            96

#define RX_TASK_PRIO        4
#define JOB_TASK_PRIO       4
#define JOB_TASK_CORE       0
#define JOB_TASK_STACK      6144

/* Tarama */
#define SPEC_OUT_BINS       1024            /* #SPEC: bin 0..1023 */
#define KICK_DUTY           60.0f           /* kalkış tekmesi (motor %20'de kalkmıyor) */
#define KICK_MS             1200   /* 800 ms rampa + 400 ms tutma */
#define RPM_SAMPLE_MS       250
#define POLL_MS             20
#define BLOCK_BUDGET_MS     1600            /* blok başına süre payı (~1.34 s) */
#define ODR_WAIT_MS         15000           /* ilk spektrum için (açılışta ~10 s) */
#define MAX_STEPS           200

/* Darbe testi */
#define IMP_THRESH_MG       1000.0f
#define IMP_PRE_S           0.1f
#define IMP_POST_S          2.0f
#define IMP_TIMEOUT_MS      10000
#define IMP_CAP_SAMPLES     (20 * 1600)     /* 10 s + gecikme + 2 s + pay; PSRAM */
#define IMP_EMA_SHIFT       9               /* DC tahmini: EMA, alfa = 1/512 */

static const char *TAG = "cmd";

typedef enum { JOB_SWEEP, JOB_IMPACT, JOB_RAW } job_type_t;

typedef struct {
    job_type_t type;
    float start, end, step;
    int settle_ms;
    int nblk;
} job_t;

static QueueHandle_t s_job_q;
static volatile bool s_abort;
static volatile bool s_busy;
static portMUX_TYPE s_busy_mux = portMUX_INITIALIZER_UNLOCKED;

/* İlerleme (UI için) */
static volatile int s_prog_type = -1;       /* job_type_t, -1 = iş yok */
static volatile int s_prog_step = -1;       /* -1 = kalkış/hazırlık */
static volatile int s_prog_n;
static volatile float s_prog_duty;

/* Çıktı: tek fwrite = satır diğer görevlerin loglarıyla karışmaz */
static char s_out[SPEC_OUT_BINS * 10 + 64];

static void out_line(const char *buf, int len)
{
    fwrite(buf, 1, len, stdout);
    fflush(stdout);
}

static void out_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void out_printf(const char *fmt, ...)
{
    char b[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b) - 1, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(b) - 2) n = sizeof(b) - 2;
    b[n++] = '\n';
    out_line(b, n);
}

/* Bekle; iptal edilirse false */
static bool wait_ms_abortable(int ms)
{
    int64_t end = esp_timer_get_time() + (int64_t)ms * 1000;
    while (esp_timer_get_time() < end) {
        if (s_abort) return false;
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
    return !s_abort;
}

static void quiet_logs(bool quiet)
{
    fft_set_quiet(quiet);
    esp_log_level_set("motor_ctrl", quiet ? ESP_LOG_WARN : ESP_LOG_INFO);
}

/* ================= SWEEP ================= */

static fft_result_t s_res;                                  /* kopya */
static float s_pow[FFT_AXIS_COUNT][FFT_BINS];               /* genlik^2 toplamı */

/* Kademe blok havuzu (PSRAM): RMS aykırı blokları ayıklamak için */
#define OUTLIER_FACTOR      3.0f
static fft_result_t *s_pool;
static int s_pool_cap;
static bool s_pool_out[2 * 20 + 4];

static float median_f(float *v, int n)
{
    for (int a = 1; a < n; a++) {           /* n <= 43: ekleme sıralaması */
        float t = v[a];
        int b = a - 1;
        while (b >= 0 && v[b] > t) { v[b + 1] = v[b]; b--; }
        v[b + 1] = t;
    }
    return (n % 2) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

/* Havuzdaki her blok için: herhangi bir eksende RMS'i diğer blokların
 * medyanının OUTLIER_FACTOR katından büyükse aykırı. Aykırı olmayan sayısı. */
static int pool_flag_outliers(int n)
{
    float tmp[2 * 20 + 4];
    int good = 0;
    for (int b = 0; b < n; b++) {
        bool out = false;
        for (int a = 0; a < FFT_AXIS_COUNT && n > 1 && !out; a++) {
            int m = 0;
            for (int o = 0; o < n; o++) {
                if (o != b) tmp[m++] = s_pool[o].rms[a];
            }
            if (s_pool[b].rms[a] > OUTLIER_FACTOR * median_f(tmp, m)) out = true;
        }
        s_pool_out[b] = out;
        if (!out) good++;
    }
    return good;
}

static int fmt_amp(char *p, size_t room, float a)
{
    if (a < 0.0f || !isfinite(a)) {
        return snprintf(p, room, ",nan");
    }
    return snprintf(p, room, ",%.2f", a);
}

/* Tarama sonucu: kademeler s_sw_stage'e yazılır, #DONE'da s_sw_pub'a kopyalanır */
static cmd_sweep_result_t s_sw_stage, s_sw_pub;
static volatile uint32_t s_sw_id;
static portMUX_TYPE s_sw_mux = portMUX_INITIALIZER_UNLOCKED;

static void run_sweep(const job_t *j)
{
    int nsteps = (int)floorf((j->end - j->start) / j->step + 1e-4f) + 1;
    if (nsteps > MAX_STEPS) nsteps = MAX_STEPS;

    /* İlk spektrum (ODR ölçümü) hazır mı */
    int64_t t_wait_end = esp_timer_get_time() + (int64_t)ODR_WAIT_MS * 1000;
    while (fft_get_count() == 0) {
        if (s_abort || esp_timer_get_time() > t_wait_end) {
            out_printf("#ERR,spektrum yok (ADXL/ODR)");
            out_printf("#ABORT");
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    quiet_logs(true);
    const uint32_t step_budget_ms = (uint32_t)j->settle_ms + (j->nblk * 2 + 6) * BLOCK_BUDGET_MS;

    s_pool_cap = j->nblk * 2 + 4;
    s_pool = heap_caps_malloc(s_pool_cap * sizeof(fft_result_t), MALLOC_CAP_SPIRAM);
    if (!s_pool) {
        out_printf("#ERR,bellek yok");
        out_printf("#ABORT");
        return;
    }
    motor_set_timeout_ms(step_budget_ms + 10000);

    s_prog_n = nsteps;
    s_sw_stage.n = 0;
    s_prog_step = -1;
    out_printf("#SWEEP,%.2f,%.2f,%.2f,%d,%d,%d", j->start, j->end, j->step,
               j->settle_ms, j->nblk, nsteps);
    out_printf("#HDR,idx,duty,rpm_mean,rpm_std,odr,df,rmsX,rmsY,rmsZ,"
               "X1X,X2X,X3X,X6X,Y1X,Y2X,Y3X,Y6X,Z1X,Z2X,Z3X,Z6X,nblk,nskip,nbad,nout");

    bool ok = true;
    bool err_abort = false;     /* kademe hatası (#ERR): sonuç yarım olarak yayınlanır */

    /* Kalkış tekmesi: motor duruyorsa ve ilk duty düşükse */
    if (motor_get_target_percent() == 0 && j->start < KICK_DUTY) {
        motor_set_duty_f(KICK_DUTY);
        ok = wait_ms_abortable(KICK_MS);
    }

    static const int harm[4] = { 1, 2, 3, 6 };

    for (int i = 0; i < nsteps && ok; i++) {
        const float duty = j->start + i * j->step;
        s_prog_step = i;
        s_prog_duty = duty;
        motor_set_duty_f(duty);

        const int64_t t_settle_end = esp_timer_get_time() + (int64_t)j->settle_ms * 1000;
        if (!wait_ms_abortable(j->settle_ms)) { ok = false; break; }

        memset(s_pow, 0, sizeof(s_pow));
        float rms2[FFT_AXIS_COUNT] = { 0 };
        double rpm_sum = 0, rpm_sq = 0;
        int rpm_n = 0, got = 0, skipped = 0, npool = 0, nout = 0;
        float odr = 0, df = 0;
        uint32_t seen = fft_get_count();
        const uint32_t bad0 = fft_get_invalid_count();
        const int64_t deadline = esp_timer_get_time() +
                                 (int64_t)(j->nblk * 2 + 6) * BLOCK_BUDGET_MS * 1000;
        int64_t next_rpm = esp_timer_get_time();
        bool timed_out = false;

        while (true) {
            int64_t now = esp_timer_get_time();
            if (s_abort) { ok = false; break; }
            if (now > deadline) { timed_out = true; break; }
            if (now >= next_rpm) {
                float r = rpm_get();
                rpm_sum += r;
                rpm_sq += (double)r * r;
                rpm_n++;
                next_rpm += (int64_t)RPM_SAMPLE_MS * 1000;
            }
            uint32_t c = fft_get_count();
            if (c != seen) {
                seen = c;
                if (fft_get_result(&s_res)) {
                    if (s_res.t_start_us < t_settle_end) {
                        skipped++;          /* bekleme bitmeden başlamış */
                    } else if (npool < s_pool_cap) {
                        memcpy(&s_pool[npool++], &s_res, sizeof(s_res));
                        int good = pool_flag_outliers(npool);
                        if (good >= j->nblk) break;
                        if (npool >= s_pool_cap) { timed_out = true; break; }
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        }
        if (!ok) break;

        /* İlk nblk aykırı olmayan blok */
        for (int b = 0; b < npool; b++) {
            if (s_pool_out[b]) { nout++; continue; }
            if (got >= j->nblk) continue;
            const fft_result_t *r = &s_pool[b];
            for (int a = 0; a < FFT_AXIS_COUNT; a++) {
                const float *m = r->spec[a];
                float *p = s_pow[a];
                for (int k = 0; k < FFT_BINS; k++) {
                    p[k] += m[k] * m[k];
                }
                rms2[a] += r->rms[a] * r->rms[a];
            }
            odr = r->odr;
            df = r->df;
            got++;
        }
        const int nbad = (int)(fft_get_invalid_count() - bad0);
        if (timed_out) {
            if (got == 0) {
                out_printf("#ERR,kademe %d: gecerli blok yok (havuz %d, gecersiz %d, aykiri %d)",
                           i, npool, nbad, nout);
                err_abort = true;
                s_abort = true;
                ok = false;
                break;
            }
            out_printf("#WARN,kademe %d: %d/%d blok (gecersiz %d, aykiri %d)",
                       i, got, j->nblk, nbad, nout);
        }

        /* Ortalama */
        for (int a = 0; a < FFT_AXIS_COUNT; a++) {
            for (int k = 0; k < FFT_BINS; k++) {
                s_pow[a][k] = sqrtf(s_pow[a][k] / got);
            }
            rms2[a] = sqrtf(rms2[a] / got);
        }
        const double rpm_mean = rpm_n ? rpm_sum / rpm_n : 0.0;
        double var = (rpm_n > 1) ? (rpm_sq - rpm_n * rpm_mean * rpm_mean) / (rpm_n - 1) : 0.0;
        const double rpm_std = var > 0 ? sqrt(var) : 0.0;
        const float f_rot = (float)(rpm_mean / 60.0);
        if (s_sw_stage.n < CMD_SWEEP_MAX_STEPS) {
            const int k = s_sw_stage.n++;
            s_sw_stage.duty[k] = duty;
            s_sw_stage.rpm[k] = (float)rpm_mean;
            s_sw_stage.x1[k] = fft_harmonic_amp(s_pow[FFT_AXIS_X], df, f_rot, 1);
            s_sw_stage.z1[k] = fft_harmonic_amp(s_pow[FFT_AXIS_Z], df, f_rot, 1);
        }

        int len = snprintf(s_out, sizeof(s_out), "#STEP,%d,%.2f,%.1f,%.1f,%.2f,%.4f,%.2f,%.2f,%.2f",
                           i, duty, rpm_mean, rpm_std, odr, df, rms2[0], rms2[1], rms2[2]);
        for (int a = 0; a < FFT_AXIS_COUNT; a++) {
            for (int h = 0; h < 4; h++) {
                len += fmt_amp(s_out + len, sizeof(s_out) - len,
                               fft_harmonic_amp(s_pow[a], df, f_rot, harm[h]));
            }
        }
        len += snprintf(s_out + len, sizeof(s_out) - len, ",%d,%d,%d,%d\n", got, skipped, nbad, nout);
        out_line(s_out, len);

        static const char axis_name[FFT_AXIS_COUNT] = { 'X', 'Y', 'Z' };
        for (int a = 0; a < FFT_AXIS_COUNT; a++) {
            len = snprintf(s_out, sizeof(s_out), "#SPEC,%d,%c", i, axis_name[a]);
            for (int k = 0; k < SPEC_OUT_BINS && len < (int)sizeof(s_out) - 12; k++) {
                len += snprintf(s_out + len, sizeof(s_out) - len, ",%.2f", s_pow[a][k]);
            }
            s_out[len++] = '\n';
            out_line(s_out, len);
        }
    }

    motor_stop();
    motor_set_timeout_ms(0);
    quiet_logs(false);
    free(s_pool);
    s_pool = NULL;
    if ((ok || err_abort) && s_sw_stage.n > 0) {
        s_sw_stage.n_planned = nsteps;
        s_sw_stage.partial = !ok;
        /* Okuyucu id'yi kopyadan önce ve sonra okur; yayın dakikalarda bir */
        portENTER_CRITICAL(&s_sw_mux);
        s_sw_id++;
        portEXIT_CRITICAL(&s_sw_mux);
        memcpy(&s_sw_pub, &s_sw_stage, sizeof(s_sw_pub));
        s_sw_pub.id = s_sw_id;
        portENTER_CRITICAL(&s_sw_mux);
        s_sw_id++;                  /* çift = yayın tamam */
        portEXIT_CRITICAL(&s_sw_mux);
    }
    out_printf(ok ? "#DONE" : "#ABORT");
}

/* ================= IMPACT ================= */

typedef struct {
    int16_t *x, *y, *z;
    volatile uint32_t n;            /* yazılmış örnek (yayın: release) */
    uint32_t last_seq;
    bool have_seq;
    volatile uint32_t gaps;         /* blok atlama veya overrun */
} imp_buf_t;

static imp_buf_t s_imp;

static void imp_hook(const adxl345_block_t *b, void *ctx)
{
    imp_buf_t *ib = (imp_buf_t *)ctx;
    if (ib->have_seq && b->seq != ib->last_seq + 1) ib->gaps++;
    if (b->overruns) ib->gaps++;
    ib->last_seq = b->seq;
    ib->have_seq = true;

    uint32_t n = ib->n;
    if (n + ADXL345_BLOCK_LEN > IMP_CAP_SAMPLES) return;    /* dolu */
    memcpy(ib->x + n, b->x, ADXL345_BLOCK_LEN * sizeof(int16_t));
    memcpy(ib->y + n, b->y, ADXL345_BLOCK_LEN * sizeof(int16_t));
    memcpy(ib->z + n, b->z, ADXL345_BLOCK_LEN * sizeof(int16_t));
    __atomic_store_n(&ib->n, n + ADXL345_BLOCK_LEN, __ATOMIC_RELEASE);
}

static int16_t *alloc_i16(size_t n)
{
    int16_t *p = heap_caps_malloc(n * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!p) p = malloc(n * sizeof(int16_t));
    return p;
}

static void run_impact(void)
{
    if (motor_get_target_percent() != 0) {
        out_printf("#ERR,motor calisiyor (once STOP)");
        return;
    }

    adxl345_stats_t st;
    int64_t t_wait_end = esp_timer_get_time() + (int64_t)ODR_WAIT_MS * 1000;
    while (true) {
        adxl345_get_stats(&st);
        if (st.odr_measured_hz > 0.0f) break;
        if (s_abort || esp_timer_get_time() > t_wait_end) {
            out_printf("#ERR,ODR olculmedi");
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    const float odr = st.odr_measured_hz;
    const float mg = ADXL345_G_PER_LSB * 1000.0f;

    memset(&s_imp, 0, sizeof(s_imp));
    s_imp.x = alloc_i16(IMP_CAP_SAMPLES);
    s_imp.y = alloc_i16(IMP_CAP_SAMPLES);
    s_imp.z = alloc_i16(IMP_CAP_SAMPLES);
    if (!s_imp.x || !s_imp.y || !s_imp.z) {
        out_printf("#ERR,bellek yok");
        goto out_free;
    }

    quiet_logs(true);
    fft_set_raw_hook(imp_hook, &s_imp);
    out_printf("#ARMED,%.1f,%.0f", odr, IMP_THRESH_MG);

    const int32_t thr_lsb = (int32_t)(IMP_THRESH_MG / mg);
    const uint32_t pre_n = (uint32_t)lroundf(IMP_PRE_S * odr);
    const uint32_t post_n = (uint32_t)lroundf(IMP_POST_S * odr);
    const int64_t t_armed = esp_timer_get_time();

    int32_t ema_q = 0;              /* DC × 2^IMP_EMA_SHIFT */
    bool ema_init = false;
    uint32_t scanned = 0;
    int64_t trig = -1;
    bool timeout = false, aborted = false;

    while (trig < 0) {
        if (s_abort) { aborted = true; break; }
        uint32_t n = __atomic_load_n(&s_imp.n, __ATOMIC_ACQUIRE);
        for (; scanned < n; scanned++) {
            int32_t v = s_imp.x[scanned];
            if (!ema_init) {
                ema_q = v << IMP_EMA_SHIFT;
                ema_init = true;
            }
            int32_t dc = ema_q >> IMP_EMA_SHIFT;
            if (abs(v - dc) > thr_lsb) {
                trig = scanned;
                break;
            }
            ema_q += v - dc;        /* EMA: dc += (v - dc) / 2^shift */
        }
        if (trig >= 0) break;
        if (esp_timer_get_time() - t_armed > (int64_t)IMP_TIMEOUT_MS * 1000) {
            timeout = true;
            break;
        }
        if (n + ADXL345_BLOCK_LEN > IMP_CAP_SAMPLES) {    /* olmamalı */
            timeout = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }

    if (trig >= 0) {
        /* Tetik sonrası veri */
        const uint32_t need = (uint32_t)trig + post_n;
        int64_t t_end = esp_timer_get_time() + (int64_t)(IMP_POST_S * 1000 + 4000) * 1000;
        while (__atomic_load_n(&s_imp.n, __ATOMIC_ACQUIRE) < need) {
            if (s_abort) { aborted = true; break; }
            if (esp_timer_get_time() > t_end) break;
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        }
    }
    fft_set_raw_hook(NULL, NULL);
    /* Kanca kaldırıldı; FFT görevi o an kancanın içindeyse bitsin */
    vTaskDelay(pdMS_TO_TICKS(50));

    if (aborted) {
        out_printf("#ABORT");
    } else if (timeout || trig < 0) {
        out_printf("#TIMEOUT");
    } else {
        uint32_t n = s_imp.n;
        uint32_t i0 = (trig > (int64_t)pre_n) ? (uint32_t)trig - pre_n : 0;
        uint32_t i1 = (uint32_t)trig + post_n;
        if (i1 > n) i1 = n;
        /* #ODR,odr,örnek sayısı,tetik indeksi,boşluk,eşik mg */
        out_printf("#ODR,%.3f,%lu,%lu,%lu,%.0f", odr, (unsigned long)(i1 - i0),
                   (unsigned long)((uint32_t)trig - i0), (unsigned long)s_imp.gaps,
                   IMP_THRESH_MG);
        char b[64];
        for (uint32_t i = i0; i < i1; i++) {
            int len = snprintf(b, sizeof(b), "#RAW,%lu,%.1f,%.1f,%.1f\n",
                               (unsigned long)(i - i0), s_imp.x[i] * mg,
                               s_imp.y[i] * mg, s_imp.z[i] * mg);
            out_line(b, len);
        }
        out_printf("#DONE");
    }
    quiet_logs(false);

out_free:
    free(s_imp.x);
    free(s_imp.y);
    free(s_imp.z);
    s_imp.x = s_imp.y = s_imp.z = NULL;
}

/* ================= RAW (teşhis) ================= */
/* RAW duty nblk: motoru duty'de çalıştırır, 3 s bekler, ardışık nblk ham bloğu
 * (LSB) PSRAM'e kopyalar, motoru durdurur ve döker:
 *   #RAWHDR,duty,odr,nblk  /  #RB,blok,seq,overruns  /  #R,i,x,y,z (LSB)  /  #DONE */
#define RAW_SETTLE_MS       3000
#define RAW_MAX_BLK         20

typedef struct {
    int16_t *x, *y, *z;
    volatile uint32_t nb;           /* kopyalanan blok */
    uint32_t want;
    uint32_t seq[RAW_MAX_BLK];
    uint32_t ovr[RAW_MAX_BLK];
} raw_buf_t;

static raw_buf_t s_raw;

static void raw_hook(const adxl345_block_t *b, void *ctx)
{
    raw_buf_t *rb = (raw_buf_t *)ctx;
    uint32_t k = rb->nb;
    if (k >= rb->want) return;
    size_t o = (size_t)k * ADXL345_BLOCK_LEN;
    memcpy(rb->x + o, b->x, ADXL345_BLOCK_LEN * sizeof(int16_t));
    memcpy(rb->y + o, b->y, ADXL345_BLOCK_LEN * sizeof(int16_t));
    memcpy(rb->z + o, b->z, ADXL345_BLOCK_LEN * sizeof(int16_t));
    rb->seq[k] = b->seq;
    rb->ovr[k] = b->overruns;
    __atomic_store_n(&rb->nb, k + 1, __ATOMIC_RELEASE);
}

static void run_raw(const job_t *j)
{
    const size_t n = (size_t)j->nblk * ADXL345_BLOCK_LEN;
    memset(&s_raw, 0, sizeof(s_raw));
    s_raw.want = j->nblk;
    s_raw.x = heap_caps_malloc(n * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    s_raw.y = heap_caps_malloc(n * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    s_raw.z = heap_caps_malloc(n * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!s_raw.x || !s_raw.y || !s_raw.z) {
        out_printf("#ERR,bellek yok");
        goto out_free;
    }
    quiet_logs(true);
    /* settle + toplama + pay; zaman aşımı hiç kapanmaz */
    motor_set_timeout_ms(RAW_SETTLE_MS + j->nblk * BLOCK_BUDGET_MS + 10000);
    bool ok = true;
    if (j->start > 0.0f) {
        if (motor_get_target_percent() == 0 && j->start < KICK_DUTY) {
            motor_set_duty_f(KICK_DUTY);
            ok = wait_ms_abortable(KICK_MS);
        }
        if (ok) motor_set_duty_f(j->start);
        if (ok) ok = wait_ms_abortable(RAW_SETTLE_MS);
    }
    if (ok) {
        fft_set_raw_hook(raw_hook, &s_raw);
        int64_t t_end = esp_timer_get_time() + (int64_t)(j->nblk + 4) * BLOCK_BUDGET_MS * 1000;
        while (__atomic_load_n(&s_raw.nb, __ATOMIC_ACQUIRE) < s_raw.want) {
            if (s_abort || esp_timer_get_time() > t_end) { ok = false; break; }
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        }
        fft_set_raw_hook(NULL, NULL);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    motor_stop();
    motor_set_timeout_ms(0);
    if (!ok) {
        out_printf("#ABORT");
    } else {
        adxl345_stats_t st;
        adxl345_get_stats(&st);
        out_printf("#RAWHDR,%.2f,%.3f,%d", j->start, st.odr_measured_hz, j->nblk);
        for (int k = 0; k < j->nblk; k++) {
            out_printf("#RB,%d,%lu,%lu", k, (unsigned long)s_raw.seq[k], (unsigned long)s_raw.ovr[k]);
        }
        char b[48];
        for (size_t i = 0; i < n; i++) {
            int len = snprintf(b, sizeof(b), "#R,%u,%d,%d,%d\n", (unsigned)i,
                               s_raw.x[i], s_raw.y[i], s_raw.z[i]);
            out_line(b, len);
            if ((i & 255) == 255) vTaskDelay(1);    /* IDLE görevi (task WDT) çalışsın */
        }
        out_printf("#DONE");
    }
    quiet_logs(false);
out_free:
    free(s_raw.x);
    free(s_raw.y);
    free(s_raw.z);
    s_raw.x = s_raw.y = s_raw.z = NULL;
}

/* ================= Görevler ================= */

static void job_task(void *arg)
{
    job_t j;
    while (true) {
        if (xQueueReceive(s_job_q, &j, portMAX_DELAY) != pdTRUE) continue;
        s_abort = false;
        s_prog_step = -1;
        s_prog_n = 0;
        s_prog_type = j.type;
        if (j.type == JOB_SWEEP) {
            run_sweep(&j);
        } else if (j.type == JOB_RAW) {
            run_raw(&j);
        } else {
            run_impact();
        }
        s_prog_type = -1;
        s_busy = false;
    }
}

/* Meşgul kontrolü + işaretleme atomik (seri komut ve UI aynı anda isteyebilir) */
static esp_err_t submit_job(const job_t *j)
{
    bool was_busy;
    portENTER_CRITICAL(&s_busy_mux);
    was_busy = s_busy;
    if (!was_busy) s_busy = true;
    portEXIT_CRITICAL(&s_busy_mux);
    if (was_busy) return ESP_ERR_INVALID_STATE;
    if (xQueueSend(s_job_q, j, 0) != pdTRUE) {
        s_busy = false;
        return ESP_FAIL;
    }
    return ESP_OK;
}

static void handle_line(char *line)
{
    char *argv[8];
    int argc = 0;
    for (char *t = strtok(line, " \t"); t && argc < 8; t = strtok(NULL, " \t")) {
        argv[argc++] = t;
    }
    if (argc == 0) return;

    if (strcasecmp(argv[0], "STOP") == 0) {
        cmd_abort(NULL);
        return;
    }
    if (strcasecmp(argv[0], "BL") == 0 && argc > 1) {
        int lv = atoi(argv[1]) ? 1 : 0;
        lcd_set_backlight_level(lv);
        out_printf("#BL,%d", lv);
        return;
    }
    if (strcasecmp(argv[0], "LCDTEST") == 0) {
        ui_request_lcd_test();
        out_printf("#LCDTEST");
        return;
    }
    if (strcasecmp(argv[0], "PINS") == 0) {
        int a, b, p, k, c;
        ui_input_get_raw(&a, &b, &p, &k, &c);
        out_printf("#PINS,A%d,B%d,PUSH%d,K0%d,enc%d", a, b, p, k, c);
        return;
    }
    if (strcasecmp(argv[0], "STAT") == 0) {
        /* #STAT,overrun,dropped,int_timeouts,fft_invalid,fft_count,odr,ui_frames,lcd_kpix,lcd_busy_ms,ui_max_ms */
        adxl345_stats_t st;
        adxl345_get_stats(&st);
        ui_stats_t us;
        ui_get_stats(&us);
        out_printf("#STAT,%lu,%lu,%lu,%lu,%lu,%.2f,%lu,%lu,%lu,%lu",
                   (unsigned long)st.overrun_count, (unsigned long)st.dropped_blocks,
                   (unsigned long)st.int_timeouts, (unsigned long)fft_get_invalid_count(),
                   (unsigned long)fft_get_count(), st.odr_measured_hz,
                   (unsigned long)us.frames, (unsigned long)(us.lcd_pixels / 1000),
                   (unsigned long)us.lcd_busy_ms, (unsigned long)us.max_loop_ms);
        return;
    }

    job_t j = { 0 };
    if (strcasecmp(argv[0], "SWEEP") == 0) {
        j.type = JOB_SWEEP;
        j.start = 40.0f; j.end = 100.0f; j.step = 2.5f; j.settle_ms = 2000; j.nblk = 3;
        if (argc > 1) j.start = strtof(argv[1], NULL);
        if (argc > 2) j.end = strtof(argv[2], NULL);
        if (argc > 3) j.step = strtof(argv[3], NULL);
        if (argc > 4) j.settle_ms = atoi(argv[4]);
        if (argc > 5) j.nblk = atoi(argv[5]);
        if (!(j.start > 0.0f && j.start <= j.end && j.end <= 100.0f && j.step > 0.0f &&
              j.settle_ms >= 0 && j.settle_ms <= 60000 && j.nblk >= 1 && j.nblk <= 20)) {
            out_printf("#ERR,gecersiz parametre: SWEEP bas son adim settle_ms blok "
                       "(0<bas<=son<=100, adim>0, settle 0..60000, blok 1..20)");
            return;
        }
    } else if (strcasecmp(argv[0], "IMPACT") == 0) {
        j.type = JOB_IMPACT;
    } else if (strcasecmp(argv[0], "RAW") == 0) {
        /* RAW duty nblk (duty 0 = motor kapalı) */
        j.type = JOB_RAW;
        j.start = (argc > 1) ? strtof(argv[1], NULL) : 0.0f;
        j.nblk = (argc > 2) ? atoi(argv[2]) : 5;
        if (!(j.start >= 0.0f && j.start <= 100.0f && j.nblk >= 1 && j.nblk <= RAW_MAX_BLK)) {
            out_printf("#ERR,gecersiz parametre: RAW duty(0..100) blok(1..%d)", RAW_MAX_BLK);
            return;
        }
    } else {
        out_printf("#ERR,bilinmeyen komut: %s (SWEEP, IMPACT, RAW, STAT, STOP)", argv[0]);
        return;
    }

    esp_err_t e = submit_job(&j);
    if (e == ESP_ERR_INVALID_STATE) {
        out_printf("#ERR,mesgul (once STOP)");
    } else if (e != ESP_OK) {
        out_printf("#ERR,kuyruk");
    }
}

static void rx_task(void *arg)
{
    char line[CMD_LINE_MAX];
    int len = 0;
    bool overflow = false;
    while (true) {
        uint8_t c;
        if (uart_read_bytes(UART_NUM, &c, 1, portMAX_DELAY) != 1) continue;
        if (c == '\r' || c == '\n') {
            if (len > 0 && !overflow) {
                line[len] = '\0';
                handle_line(line);
            }
            len = 0;
            overflow = false;
        } else if (len < CMD_LINE_MAX - 1) {
            line[len++] = (char)c;
        } else {
            overflow = true;
        }
    }
}

bool cmd_is_busy(void)
{
    return s_busy;
}

void cmd_abort(const char *who)
{
    s_abort = true;
    motor_stop();
    if (who) {
        out_printf("#STOPPED,%s", who);
    } else {
        out_printf("#STOPPED");
    }
}

esp_err_t cmd_start_sweep_default(void)
{
    /* UI taraması %90'da biter (pervane B ile yüksek hızda silikon kopma/çarpma
     * riski). Seri SWEEP varsayılanı (%100) değişmedi. */
    job_t j = { .type = JOB_SWEEP, .start = 40.0f, .end = UI_SWEEP_END, .step = 2.5f,
                .settle_ms = 2000, .nblk = 3 };
    esp_err_t e = submit_job(&j);
    if (e == ESP_OK) out_printf("#UI,SWEEP");
    return e;
}

void cmd_get_progress(cmd_progress_t *p)
{
    int t = s_prog_type;
    p->busy = s_busy;
    p->sweep = (t == JOB_SWEEP);
    p->impact = (t == JOB_IMPACT);
    p->step = s_prog_step;
    p->nsteps = s_prog_n;
    p->duty = s_prog_duty;
}

esp_err_t cmd_init(void)
{
    ESP_RETURN_ON_ERROR(uart_driver_install(UART_NUM, RX_BUF, 0, 0, NULL, 0), TAG, "uart driver");
    uart_vfs_dev_use_driver(UART_NUM);      /* stdout artık sürücü üzerinden (görev güvenli) */

    s_job_q = xQueueCreate(1, sizeof(job_t));
    ESP_RETURN_ON_FALSE(s_job_q, ESP_ERR_NO_MEM, TAG, "kuyruk");
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(job_task, "cmd_job", JOB_TASK_STACK, NULL,
                                                JOB_TASK_PRIO, NULL, JOB_TASK_CORE) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "job task");
    ESP_RETURN_ON_FALSE(xTaskCreate(rx_task, "cmd_rx", 3072, NULL, RX_TASK_PRIO, NULL) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "rx task");
    ESP_LOGI(TAG, "Komutlar: SWEEP [bas son adim settle_ms blok], IMPACT, RAW, STAT, STOP (%d baud)",
             CONFIG_ESP_CONSOLE_UART_BAUDRATE);
    return ESP_OK;
}

uint32_t cmd_sweep_result_id(void)
{
    portENTER_CRITICAL(&s_sw_mux);
    uint32_t id = s_sw_id;
    portEXIT_CRITICAL(&s_sw_mux);
    return id & 1 ? id - 1 : id;    /* yazım sürüyorsa önceki */
}

bool cmd_get_sweep_result(cmd_sweep_result_t *out)
{
    for (int tries = 0; tries < 3; tries++) {
        uint32_t a = cmd_sweep_result_id();
        uint32_t raw;
        portENTER_CRITICAL(&s_sw_mux);
        raw = s_sw_id;
        portEXIT_CRITICAL(&s_sw_mux);
        if (a == 0) return false;
        if (raw & 1) { vTaskDelay(1); continue; }
        memcpy(out, &s_sw_pub, sizeof(*out));
        portENTER_CRITICAL(&s_sw_mux);
        raw = s_sw_id;
        portEXIT_CRITICAL(&s_sw_mux);
        if (raw == a) {
            out->id = a;
            return true;
        }
    }
    return false;
}
