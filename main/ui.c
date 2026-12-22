/*
 * TFT + encoder arayüzü - bkz. ui.h
 *
 * Encoder konumları: PANO → FFT → SONUÇ → KONTROL:DUTY → KONTROL:MOTOR → KONTROL:TARAMA
 * → (başa döner). KONTROL sayfasında encoder imleci öğeler arasında gezdirir;
 * DUTY'de PUSH düzenleme moduna girer (encoder %5 adımla duty değiştirir, PUSH
 * çıkar). FFT sayfasında PUSH ekseni değiştirir. K0 her yerde ACİL DUR
 * (ui_input görevi doğrudan cmd_abort çağırır).
 *
 * Çizim: sabit metinler sayfaya girişte bir kez; değerler alan önbelleğiyle
 * (metin ya da renk değişmediyse gönderilmez). FFT grafiği yalnız yeni blokta
 * veya eksen değişince yeniden çizilir.
 *
 * DURUM: her yeni FFT bloğunda, motor çalışıyor, RPM > 0, blok son duty
 * değişikliğinden UI_SETTLE_MS sonra başlamış ve RPM referans aralığındaysa
 * oran = max(X1X/refX(rpm), Z1X/refZ(rpm)); > UI_UNBAL_RATIO → DENGESİZ.
 * RPM makullüğü: TCRT RPM duty'nin beklenen aralığı (ref_table.h, ±%20) dışındaysa
 * f_rot spektrumdan tahmin edilir (fft_frot_estimate, 6X ile doğrulama); doğrulanırsa
 * o RPM kullanılır (PANO'da "(FFT)"), doğrulanmazsa DURUM "RPM GEÇERSİZ".
 * Uyuşmazlık: TCRT aralık içinde olsa da FFT doğrulandıysa, FFT 1X'i (X ya da Z)
 * sağlam zarfın UI_FFT_STRONG katından büyükse ve TCRT'den UI_FFT_MISMATCH'ten fazla
 * sapıyorsa FFT RPM'i kullanılır (sağlamda 1X zayıf olduğundan devreye girmez).
 * Gösterilen karar son UI_VOTE_N bloğun çoğunluğu (duty değişince sıfırlanır).
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_check.h"
#include "motor_ctrl.h"
#include "rpm.h"
#include "fft.h"
#include "cmd.h"
#include "lcd.h"
#include "ui_input.h"
#include "ref_table.h"
#include "ui.h"

#define TASK_STACK          6144
#define LOOP_MS             50
#define KICK_DUTY           60          /* cmd.c ile aynı kalkış tekmesi */
#define KICK_MS             1200
#define DUTY_STEP           5
#define ESTOP_BANNER_MS     3000
#define RES_STALE_MS        4000        /* bu süre yeni blok yoksa değerler "—" */

static const char *TAG = "ui";

/* ---------- Durum ---------- */

typedef enum { POS_DASH, POS_FFT, POS_RES, POS_K_DUTY, POS_K_MOTOR, POS_K_SWEEP, POS_COUNT } pos_t;
typedef enum { PAGE_DASH, PAGE_FFT, PAGE_RES, PAGE_CTRL, PAGE_COUNT } page_t;
typedef enum { ST_NONE, ST_NORMAL, ST_UNBAL, ST_RPMBAD } status_t;
typedef enum { SRC_TCRT, SRC_FFT, SRC_BAD, SRC_FFT_MISMATCH } rpm_src_t;

static int s_pos;
static int s_drawn_page = -1;
static volatile bool s_lcd_test;
static bool s_edit;
static int s_set_duty = 50;
static int s_axis;                      /* FFT sayfası ekseni */

static fft_result_t *s_res;             /* PSRAM kopyası */
static bool s_have_res;
static uint32_t s_seen;
static int64_t s_res_time_us;           /* kopyalandığı an */
static float s_res_rpm;                 /* son blokta kullanılan RPM (TCRT ya da FFT yedeği) */
static rpm_src_t s_rpm_src = SRC_TCRT;  /* son bloğun RPM kaynağı */
static float s_rpm_fft = -1.0f;         /* son blok FFT tahmini (RPM), -1 = yok */
static bool s_rpm_fft_ok;               /* 6X ile doğrulandı */
static float s_fft_strong = -1.0f;      /* FFT 1X / sağlam zarf (X ya da Z maks.), -1 = yok */
static float s_x1 = -1, s_z1 = -1;      /* son blok 1X (mg), -1 = yok */
static float s_ratio = -1;              /* son blok oranı, -1 = karar yok */

static status_t s_votes[UI_VOTE_N];
static float s_vratio[UI_VOTE_N];        /* oylardaki blok oranları (karar yoksa -1) */
static int s_nvotes;
static int64_t s_vote_chg;

static bool s_kick;
static int64_t s_kick_end;
static int s_kick_target;
static int64_t s_estop_until;
static bool s_plot_dirty = true;
static bool s_sw_dirty = true;         /* SONUÇ grafiği yeniden çizilmeli */

static ui_stats_t s_stats;

/* ---------- Alan önbelleği ---------- */

enum {
    F_TAB0, F_TAB1, F_TAB2, F_TAB3, F_HINFO,
    F_R_L1, F_R_L2, F_R_DEC, F_R_STAT, F_R_RPMBAD,
    F_D_DUTY, F_D_RPM, F_D_RPMSRC, F_D_FROT, F_D_RX, F_D_RY, F_D_RZ, F_D_X1, F_D_Z1, F_D_RATIO, F_D_STATUS,
    F_F_INFO, F_F_1X, F_F_3X, F_F_6X,
    F_C_DUTY, F_C_MOTOR, F_C_SWEEP, F_C_INFO, F_C_INFO2,
    F_COUNT
};

typedef struct {
    char s[48];
    uint16_t fg, bg;
    bool valid;
} field_t;

static field_t s_f[F_COUNT];
static int s_prog_px = -1;

static void field(int id, int x, int y, int n, int scale, lcd_align_t al,
                  uint16_t fg, uint16_t bg, const char *fmt, ...) __attribute__((format(printf, 9, 10)));
static void field(int id, int x, int y, int n, int scale, lcd_align_t al,
                  uint16_t fg, uint16_t bg, const char *fmt, ...)
{
    char b[48];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    field_t *f = &s_f[id];
    if (f->valid && f->fg == fg && f->bg == bg && strcmp(f->s, b) == 0) return;
    lcd_text(x, y, b, fg, bg, scale, n, al);
    strcpy(f->s, b);
    f->fg = fg;
    f->bg = bg;
    f->valid = true;
}

static void invalidate_fields(void)
{
    for (int i = 0; i < F_COUNT; i++) s_f[i].valid = false;
    s_prog_px = -1;
    s_plot_dirty = true;
    s_sw_dirty = true;
}

/* ---------- Referans ---------- */

static float ref_interp(const float *tab, float rpm)
{
    if (rpm <= ref_rpm[0]) return tab[0];
    for (int i = 1; i < REF_N; i++) {
        if (rpm <= ref_rpm[i]) {
            float t = (rpm - ref_rpm[i - 1]) / (ref_rpm[i] - ref_rpm[i - 1]);
            return tab[i - 1] + t * (tab[i] - tab[i - 1]);
        }
    }
    return tab[REF_N - 1];
}

/* ---------- RPM makullüğü ve FFT yedeği (tools/rpm_check.py ile aynı) ---------- */

/* Duty için beklenen RPM aralığı; tablo dışı duty: false */
bool ui_rpm_range(float duty, float *lo, float *hi, float *mid)
{
    if (duty < ref_duty[0] || duty > ref_duty[REF_DUTY_N - 1]) return false;
    int i = 1;
    while (i < REF_DUTY_N - 1 && duty > ref_duty[i]) i++;
    const float t = (duty - ref_duty[i - 1]) / (ref_duty[i] - ref_duty[i - 1]);
    *lo = ref_rpm_lo[i - 1] + t * (ref_rpm_lo[i] - ref_rpm_lo[i - 1]);
    *hi = ref_rpm_hi[i - 1] + t * (ref_rpm_hi[i] - ref_rpm_hi[i - 1]);
    *mid = ref_rpm_mid[i - 1] + t * (ref_rpm_mid[i] - ref_rpm_mid[i - 1]);
    return true;
}

static float s_med_buf[FFT_BINS];

static int cmp_float(const void *a, const void *b)
{
    const float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* f_rot tahmini: P = X² + Z²; beklenen f_rot ±%25 penceresinde en büyük bin
 * (kenarda ise red), parabolik interpolasyon. Doğrulama: 6f ±%3 penceresinin
 * P maksimumu ≥ UI_FFT_6X_RATIO × (6f ±%15 komşuluğunun, ±%3 hariç, medyanı).
 * 6f·1.03 Nyquist üstündeyse doğrulanamaz. Dönüş f (Hz) ya da -1. */
static float fft_frot_estimate(const fft_result_t *r, float f_exp, bool *ok)
{
    const float *x = r->spec[FFT_AXIS_X], *z = r->spec[FFT_AXIS_Z];
    const float df = r->df;
    const int n = FFT_BINS;
    *ok = false;
    if (df <= 0.0f || f_exp <= 0.0f) return -1.0f;
#define P(k) (x[k] * x[k] + z[k] * z[k])
    int i0 = (int)ceilf(f_exp * (1.0f - UI_FFT_WIN1) / df);
    int i1 = (int)floorf(f_exp * (1.0f + UI_FFT_WIN1) / df);
    if (i0 < 3) i0 = 3;
    if (i1 > n - 2) i1 = n - 2;
    if (i1 <= i0 + 1) return -1.0f;
    int im = i0;
    float pm = P(i0);
    for (int k = i0 + 1; k <= i1; k++) {
        if (P(k) > pm) { pm = P(k); im = k; }
    }
    if (im == i0 || im == i1) return -1.0f;
    const float a = sqrtf(P(im - 1)), b = sqrtf(pm), c = sqrtf(P(im + 1));
    const float den = a - 2.0f * b + c;
    const float f = (im + (den != 0.0f ? 0.5f * (a - c) / den : 0.0f)) * df;

    const float f6 = 6.0f * f;
    const int j0 = (int)ceilf(f6 * (1.0f - UI_FFT_WIN6) / df);
    const int j1 = (int)floorf(f6 * (1.0f + UI_FFT_WIN6) / df);
    if (j1 >= n - 1) return f;              /* 6X Nyquist üstü: doğrulanamaz */
    int k0 = (int)ceilf(f6 * (1.0f - UI_FFT_NB6) / df);
    int k1 = (int)floorf(f6 * (1.0f + UI_FFT_NB6) / df);
    if (k1 > n - 1) k1 = n - 1;
    float p6 = 0.0f;
    for (int k = j0; k <= j1; k++) if (P(k) > p6) p6 = P(k);
    int m = 0;
    for (int k = k0; k < j0; k++) s_med_buf[m++] = P(k);
    for (int k = j1 + 1; k <= k1; k++) s_med_buf[m++] = P(k);
#undef P
    if (m == 0) return f;
    qsort(s_med_buf, m, sizeof(float), cmp_float);
    const float med = (m & 1) ? s_med_buf[m / 2] : 0.5f * (s_med_buf[m / 2 - 1] + s_med_buf[m / 2]);
    *ok = (med > 0.0f) ? (p6 >= UI_FFT_6X_RATIO * med) : (p6 > 0.0f);
    return f;
}

/* ---------- Veri ---------- */

static void votes_reset(void)
{
    s_nvotes = 0;
    for (int i = 0; i < UI_VOTE_N; i++) {
        s_votes[i] = ST_NONE;
        s_vratio[i] = -1.0f;
    }
}

/* Son UI_VOTE_N bloğun geçerli oranlarının medyanı; 2 geçerli oranda küçüğü
 * (alt medyan). Böylece gösterilen oran > eşik ⇔ çoğunluk kararı DENGESİZ.
 * 2'den az geçerli oran: -1. */
static float ratio_median(void)
{
    float v[UI_VOTE_N];
    int n = 0;
    for (int i = 0; i < s_nvotes; i++) {
        if (s_votes[i] == ST_NORMAL || s_votes[i] == ST_UNBAL) v[n++] = s_vratio[i];
    }
    if (n < 2) return -1.0f;
    for (int a = 1; a < n; a++) {
        float t = v[a];
        int b = a - 1;
        while (b >= 0 && v[b] > t) { v[b + 1] = v[b]; b--; }
        v[b + 1] = t;
    }
    return v[(n - 1) / 2];
}

static status_t current_status(void);
static const char *st_name(status_t st)
{
    return st == ST_UNBAL ? "DENGESIZ" : st == ST_NORMAL ? "NORMAL" : st == ST_RPMBAD ? "RPM_GECERSIZ" : "-";
}

static void poll_fft(void)
{
    uint32_t c = fft_get_count();
    if (c == s_seen) return;
    s_seen = c;
    if (!fft_get_result(s_res)) return;
    s_have_res = true;
    s_res_time_us = esp_timer_get_time();
    s_plot_dirty = true;

    const float rpm_tcrt = rpm_get();
    const int duty = motor_get_target_percent();
    const int64_t chg = motor_get_change_us();
    const bool settled = s_res->t_start_us >= chg + (int64_t)UI_SETTLE_MS * 1000;

    /* RPM makullüğü: TCRT duty'nin beklenen aralığı dışındaysa FFT yedeği */
    float lo = 0, hi = 0, mid = 0;
    const bool have_range = duty > 0 && ui_rpm_range((float)duty, &lo, &hi, &mid);
    s_rpm_fft = -1.0f;
    s_rpm_fft_ok = false;
    if (have_range) {
        const float f = fft_frot_estimate(s_res, mid / 60.0f, &s_rpm_fft_ok);
        if (f > 0.0f) s_rpm_fft = f * 60.0f;
    }
    /* FFT 1X gücü: bulunan f'deki 1X / sağlam zarf (X ya da Z) */
    s_fft_strong = -1.0f;
    if (s_rpm_fft_ok && s_rpm_fft >= REF_RPM_MIN && s_rpm_fft <= REF_RPM_MAX) {
        const float ff = s_rpm_fft / 60.0f;
        const float sx = fft_harmonic_amp(s_res->spec[FFT_AXIS_X], s_res->df, ff, 1) / ref_interp(ref_x1x, s_rpm_fft);
        const float sz = fft_harmonic_amp(s_res->spec[FFT_AXIS_Z], s_res->df, ff, 1) / ref_interp(ref_z1x, s_rpm_fft);
        s_fft_strong = sx > sz ? sx : sz;
    }
    float rpm = rpm_tcrt;
    s_rpm_src = SRC_TCRT;
    if (have_range && (rpm_tcrt < lo || rpm_tcrt > hi)) {
        if (s_rpm_fft_ok) {
            rpm = s_rpm_fft;
            s_rpm_src = SRC_FFT;
        } else {
            rpm = -1.0f;
            s_rpm_src = SRC_BAD;
        }
    } else if (have_range && s_rpm_fft_ok && s_fft_strong > UI_FFT_STRONG && rpm_tcrt > 0.0f &&
               fabsf(s_rpm_fft / rpm_tcrt - 1.0f) > UI_FFT_MISMATCH) {
        /* Uyuşmazlık: güçlü, doğrulanmış FFT 1X'i TCRT'den >%10 farklı → TCRT geçersiz */
        rpm = s_rpm_fft;
        s_rpm_src = SRC_FFT_MISMATCH;
    }
    s_res_rpm = rpm > 0.0f ? rpm : 0.0f;

    s_x1 = s_z1 = -1.0f;
    if (rpm > 0.0f) {
        s_x1 = fft_harmonic_amp(s_res->spec[FFT_AXIS_X], s_res->df, rpm / 60.0f, 1);
        s_z1 = fft_harmonic_amp(s_res->spec[FFT_AXIS_Z], s_res->df, rpm / 60.0f, 1);
    }

    status_t st = ST_NONE;
    s_ratio = -1.0f;
    if (duty > 0 && settled && s_rpm_src == SRC_BAD) {
        st = ST_RPMBAD;
    } else if (duty > 0 && settled && rpm > 0.0f && s_x1 >= 0.0f && s_z1 >= 0.0f &&
               rpm >= REF_RPM_MIN && rpm <= REF_RPM_MAX) {
        const float rx = s_x1 / ref_interp(ref_x1x, rpm);
        const float rz = s_z1 / ref_interp(ref_z1x, rpm);
        s_ratio = rx > rz ? rx : rz;
        st = (s_ratio > UI_UNBAL_RATIO) ? ST_UNBAL : ST_NORMAL;
    }

    if (chg != s_vote_chg) {            /* duty değişti: eski kararlar geçersiz */
        votes_reset();
        s_vote_chg = chg;
    }
    memmove(&s_votes[1], &s_votes[0], (UI_VOTE_N - 1) * sizeof(s_votes[0]));
    memmove(&s_vratio[1], &s_vratio[0], (UI_VOTE_N - 1) * sizeof(s_vratio[0]));
    s_votes[0] = st;
    s_vratio[0] = s_ratio;
    if (s_nvotes < UI_VOTE_N) s_nvotes++;

    /* Blok kaydı (seri iş sürerken yazılmaz, tarama çıktısına karışmasın):
     * #UIB,t_ms,seq,duty,rpm_tcrt,X1X,Z1X,blok_oran,blok_karar,DURUM,oran_medyan,
     *      rpm_fft,fft_dogrulandi,kaynak(TCRT|FFT|GEC|FFTU),rpm_alt,rpm_ust,fft_guc
     * (FFT: TCRT aralık dışı; FFTU: uyuşmazlık kuralı; fft_guc: FFT 1X / sağlam zarf)
     * X1X/Z1X/oran kaynaktaki RPM ile hesaplanır. */
    if (!cmd_is_busy()) {
        const status_t cur = current_status();
        char line[200];
        static const char *src_name[4] = { "TCRT", "FFT", "GEC", "FFTU" };
        int len = snprintf(line, sizeof(line),
                           "#UIB,%lld,%lu,%d,%.0f,%.1f,%.1f,%.2f,%s,%s,%.2f,%.0f,%d,%s,%.0f,%.0f,%.2f\n",
                           (long long)(esp_timer_get_time() / 1000), (unsigned long)s_res->seq,
                           duty, rpm_tcrt, s_x1, s_z1, s_ratio, st_name(st), st_name(cur),
                           (cur == ST_NORMAL || cur == ST_UNBAL) ? ratio_median() : -1.0f,
                           s_rpm_fft, s_rpm_fft_ok ? 1 : 0, src_name[s_rpm_src],
                           have_range ? lo : -1.0f, have_range ? hi : -1.0f, s_fft_strong);
        if (len > 0 && len < (int)sizeof(line)) {
            fwrite(line, 1, len, stdout);
            fflush(stdout);
        }
    }
}

static status_t current_status(void)
{
    if (motor_get_target_percent() == 0) {
        votes_reset();
        return ST_NONE;
    }
    if (s_nvotes > 0 && s_votes[0] == ST_RPMBAD) return ST_RPMBAD;    /* son blok: hemen göster */
    int nu = 0, nn = 0;
    for (int i = 0; i < s_nvotes; i++) {
        if (s_votes[i] == ST_UNBAL) nu++;
        else if (s_votes[i] == ST_NORMAL) nn++;
    }
    const int need = UI_VOTE_N / 2 + 1;
    if (nu >= need) return ST_UNBAL;
    if (nn >= need) return ST_NORMAL;
    return ST_NONE;
}

static bool res_fresh(void)
{
    return s_have_res && (esp_timer_get_time() - s_res_time_us) < (int64_t)RES_STALE_MS * 1000;
}

/* ---------- Motor (KONTROL sayfası) ---------- */

static void kick_cancel(void)
{
    s_kick = false;
}

static void motor_toggle(void)
{
    if (cmd_is_busy()) return;
    if (s_kick || motor_get_target_percent() != 0) {
        kick_cancel();
        motor_stop();
        return;
    }
    if (s_set_duty <= 0) return;
    if (s_set_duty < KICK_DUTY) {
        motor_set_duty(KICK_DUTY);      /* statik sürtünme: kalkış tekmesi */
        s_kick = true;
        s_kick_end = esp_timer_get_time() + (int64_t)KICK_MS * 1000;
        s_kick_target = s_set_duty;
    } else {
        motor_set_duty(s_set_duty);
    }
}

static void kick_tick(void)
{
    if (!s_kick || esp_timer_get_time() < s_kick_end) return;
    s_kick = false;
    /* Bu arada tarama başladıysa, K0/STOP geldiyse veya zaman aşımı olduysa dokunma */
    if (!cmd_is_busy() && motor_get_target_percent() == KICK_DUTY) {
        motor_set_duty(s_kick_target);
    }
}

/* ---------- Ortak başlık ---------- */

static page_t page_of(int pos)
{
    return pos == POS_DASH ? PAGE_DASH : pos == POS_FFT ? PAGE_FFT : pos == POS_RES ? PAGE_RES : PAGE_CTRL;
}

static void draw_header(page_t pg)
{
    static const char *tabs[PAGE_COUNT] = { " PANO ", " FFT ", " SONUÇ ", " KONTROL " };
    static const int tx[PAGE_COUNT] = { 0, 48, 88, 144 };
    for (int i = 0; i < PAGE_COUNT; i++) {
        bool on = (i == (int)pg);
        field(F_TAB0 + i, tx[i], 2, 0, 1, LCD_ALIGN_LEFT, on ? C_WHITE : C_GRAY,
              on ? C_BLUE : C_NAVY, "%s", tabs[i]);
    }

    /* Sağ bilgi alanı: x 224..319, 12 karakter */
    cmd_progress_t p;
    cmd_get_progress(&p);
    const int64_t now = esp_timer_get_time();
    const int duty = motor_get_target_percent();
#define HINFO(fg, bg, ...) field(F_HINFO, 224, 2, 12, 1, LCD_ALIGN_RIGHT, fg, bg, __VA_ARGS__)
    if (now < s_estop_until) {
        HINFO(C_WHITE, C_RED, "ACİL DUR");
    } else if (p.sweep) {
        if (p.step < 0) HINFO(C_YELLOW, C_NAVY, "KALKIŞ");
        else HINFO(C_YELLOW, C_NAVY, "TARAMA %d/%d", p.step + 1, p.nsteps);
    } else if (p.impact) {
        HINFO(C_YELLOW, C_NAVY, "DARBE TESTİ");
    } else if (p.busy) {
        HINFO(C_YELLOW, C_NAVY, "SERİ İŞ");
    } else if (duty > 0) {
        HINFO(C_GREEN, C_NAVY, "%%%d %lus", duty,
              (unsigned long)((motor_get_remaining_ms() + 999) / 1000));
    } else {
        HINFO(C_GRAY, C_NAVY, "MOTOR KAPALI");
    }
#undef HINFO
}

static void enter_page(page_t pg)
{
    invalidate_fields();
    lcd_fill(0, 0, LCD_W, 20, C_NAVY);
    lcd_fill(0, 20, LCD_W, LCD_H - 20, C_BLACK);
    s_drawn_page = pg;

    if (pg == PAGE_DASH) {
        static const int cx[3] = { 8, 114, 220 };
        static const char *l1[3] = { "DUTY", "RPM", "1X (Hz)" };
        static const char *l2[3] = { "RMS X (mg)", "RMS Y (mg)", "RMS Z (mg)" };
        static const char *l3[3] = { "1X X (mg)", "1X Z (mg)", "ORAN 3 blok" };
        for (int i = 0; i < 3; i++) {
            lcd_text(cx[i], 24, l1[i], C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
            lcd_text(cx[i], 78, l2[i], C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
            lcd_text(cx[i], 132, l3[i], C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
        }
    } else if (pg == PAGE_FFT) {
        lcd_text(272, 22, "Hz", C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
    } else if (pg == PAGE_CTRL) {
        lcd_text(8, 224, "PUSH: seç/değiştir   K0: ACİL DUR", C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
    }
}

/* ---------- PANO ---------- */

static void fmt_val(char *b, size_t n, float v)
{
    if (v < 0.0f || !isfinite(v)) snprintf(b, n, "—");
    else snprintf(b, n, "%.0f", v);
}

static void update_dash(void)
{
    char b[16];
    const int duty = motor_get_target_percent();
    const bool fresh0 = res_fresh() && duty > 0;
    const rpm_src_t src = fresh0 ? s_rpm_src : SRC_TCRT;
    const bool use_fft = (src == SRC_FFT || src == SRC_FFT_MISMATCH);
    const float rpm = use_fft ? s_res_rpm : rpm_get();
    field(F_D_DUTY, 8, 40, 6, 2, LCD_ALIGN_LEFT, C_WHITE, C_BLACK, "%%%d", duty);
    field(F_D_RPM, 114, 40, 6, 2, LCD_ALIGN_LEFT, src == SRC_TCRT ? C_WHITE : C_YELLOW, C_BLACK, "%.0f", rpm);
    if (use_fft) field(F_D_RPMSRC, 146, 24, 9, 1, LCD_ALIGN_LEFT, C_YELLOW, C_BLACK, "(FFT)");
    else if (src == SRC_BAD) field(F_D_RPMSRC, 146, 24, 9, 1, LCD_ALIGN_LEFT, C_YELLOW, C_BLACK, "GEÇERSİZ");
    else field(F_D_RPMSRC, 146, 24, 9, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK, " ");
    if (rpm > 0.0f) field(F_D_FROT, 220, 40, 6, 2, LCD_ALIGN_LEFT, C_WHITE, C_BLACK, "%.1f", rpm / 60.0f);
    else field(F_D_FROT, 220, 40, 6, 2, LCD_ALIGN_LEFT, C_WHITE, C_BLACK, "—");

    const bool fresh = res_fresh();
    const int ids[3] = { F_D_RX, F_D_RY, F_D_RZ };
    static const int cx[3] = { 8, 114, 220 };
    for (int a = 0; a < 3; a++) {
        fmt_val(b, sizeof(b), fresh ? s_res->rms[a] : -1.0f);
        field(ids[a], cx[a], 94, 6, 2, LCD_ALIGN_LEFT, C_WHITE, C_BLACK, "%s", b);
    }
    fmt_val(b, sizeof(b), fresh ? s_x1 : -1.0f);
    field(F_D_X1, 8, 148, 6, 2, LCD_ALIGN_LEFT, C_WHITE, C_BLACK, "%s", b);
    fmt_val(b, sizeof(b), fresh ? s_z1 : -1.0f);
    field(F_D_Z1, 114, 148, 6, 2, LCD_ALIGN_LEFT, C_WHITE, C_BLACK, "%s", b);

    const status_t st = current_status();
    const float med = (st == ST_NORMAL || st == ST_UNBAL) ? ratio_median() : -1.0f;
    if (fresh && med >= 0.0f) {
        field(F_D_RATIO, 220, 148, 6, 2, LCD_ALIGN_LEFT,
              med > UI_UNBAL_RATIO ? C_RED : C_WHITE, C_BLACK, "%.1fx", med);
    } else {
        field(F_D_RATIO, 220, 148, 6, 2, LCD_ALIGN_LEFT, C_WHITE, C_BLACK, "—");
    }

    if (st == ST_UNBAL) {
        field(F_D_STATUS, 4, 188, 13, 3, LCD_ALIGN_CENTER, C_WHITE, C_RED, "DENGESİZ");
    } else if (st == ST_NORMAL) {
        field(F_D_STATUS, 4, 188, 13, 3, LCD_ALIGN_CENTER, C_WHITE, C_GREEN, "NORMAL");
    } else if (st == ST_RPMBAD) {
        field(F_D_STATUS, 4, 188, 13, 3, LCD_ALIGN_CENTER, C_BLACK, C_YELLOW, "RPM GEÇERSİZ");
    } else {
        field(F_D_STATUS, 4, 188, 13, 3, LCD_ALIGN_CENTER, C_GRAY, C_DGRAY, "—");
    }
}

/* ---------- FFT ---------- */

#define PLOT_X      28
#define PLOT_Y      40
#define PLOT_W      292
#define PLOT_H      176
#define PLOT_FMAX   770.0f
#define DB_MIN      (-10.0f)
#define DB_MAX      70.0f

static const uint16_t s_axis_col[3] = { RGB565(255, 110, 60), RGB565(40, 200, 80), RGB565(80, 150, 255) };
#define C_M1X       C_YELLOW
#define C_M3X       C_WHITE
#define C_M6X       C_MAGENTA

typedef struct {
    int16_t top[PLOT_W];        /* çubuğun en üst satırı (0 = tepe, PLOT_H = çubuk yok) */
    uint8_t mark[PLOT_W];       /* 0, 1, 3, 6 */
    uint16_t bar;
} plot_ctx_t;

static plot_ctx_t s_plot;

static int db_to_row(float db)
{
    float r = (DB_MAX - db) * PLOT_H / (DB_MAX - DB_MIN);
    if (r < 0) r = 0;
    if (r > PLOT_H) r = PLOT_H;
    return (int)r;
}

static void plot_fn(void *vctx, uint16_t *buf, int y0, int rows, int w)
{
    const plot_ctx_t *p = vctx;
    /* Izgara: 1, 10, 100, 1000 mg (0, 20, 40, 60 dB) */
    static int grid[4] = { -1 };
    if (grid[0] < 0) {
        for (int i = 0; i < 4; i++) grid[i] = db_to_row(20.0f * i);
    }
    for (int r = 0; r < rows; r++) {
        const int y = y0 + r;
        const bool is_grid = (y == grid[0] || y == grid[1] || y == grid[2] || y == grid[3]);
        const bool dash = ((y / 3) & 1) == 0;
        uint16_t *line = buf + r * w;
        for (int x = 0; x < w; x++) {
            uint16_t c;
            const uint8_t m = p->mark[x];
            if (m && dash) {
                c = (m == 1) ? C_M1X : (m == 3) ? C_M3X : C_M6X;
            } else if (y >= p->top[x]) {
                c = p->bar;
            } else if (is_grid || x == 0) {
                c = C_DGRAY;
            } else {
                c = C_BLACK;
            }
            line[x] = c;
        }
    }
}

static void draw_plot(void)
{
    plot_ctx_t *p = &s_plot;
    p->bar = s_axis_col[s_axis];
    memset(p->mark, 0, sizeof(p->mark));
    for (int x = 0; x < PLOT_W; x++) p->top[x] = PLOT_H;

    if (s_have_res) {
        const float *m = s_res->spec[s_axis];
        const float df = s_res->df;
        const float fpp = PLOT_FMAX / PLOT_W;           /* Hz / piksel */
        for (int x = 0; x < PLOT_W; x++) {
            int k0 = (int)ceilf(x * fpp / df);
            int k1 = (int)floorf((x + 1) * fpp / df);
            if (k0 < 1) k0 = 1;                          /* DC yok */
            if (k1 >= FFT_BINS) k1 = FFT_BINS - 1;
            if (k1 < k0) k1 = k0;
            if (k0 >= FFT_BINS) break;                   /* Nyquist üstü */
            float a = 0.0f;
            for (int k = k0; k <= k1; k++) if (m[k] > a) a = m[k];
            float db = 20.0f * log10f(a > 1e-3f ? a : 1e-3f);
            p->top[x] = (int16_t)db_to_row(db);
        }
        const float f_rot = s_res_rpm / 60.0f;
        if (f_rot > 0.0f) {
            static const int h[3] = { 6, 3, 1 };         /* 1X en üstte kalsın */
            for (int i = 0; i < 3; i++) {
                int x = (int)lroundf(h[i] * f_rot / fpp);
                if (x >= 0 && x < PLOT_W) p->mark[x] = (uint8_t)h[i];
            }
        }
    }
    lcd_render(PLOT_X, PLOT_Y, PLOT_W, PLOT_H, plot_fn, p);
}

static void update_fft(void)
{
    static const char axn[3] = { 'X', 'Y', 'Z' };
    const uint16_t ac = s_axis_col[s_axis];
    if (s_have_res) {
        field(F_F_INFO, 0, 22, 14, 1, LCD_ALIGN_LEFT, ac, C_BLACK, "%c rms %.0fmg", axn[s_axis],
              s_res->rms[s_axis]);
    } else {
        field(F_F_INFO, 0, 22, 14, 1, LCD_ALIGN_LEFT, ac, C_BLACK, "%c veri yok", axn[s_axis]);
    }
    const float f = s_have_res ? s_res_rpm / 60.0f : 0.0f;
    if (f > 0.0f) {
        field(F_F_1X, 112, 22, 7, 1, LCD_ALIGN_LEFT, C_M1X, C_BLACK, "1X:%.0f", f);
        field(F_F_3X, 168, 22, 7, 1, LCD_ALIGN_LEFT, C_M3X, C_BLACK, "3X:%.0f", 3 * f);
        field(F_F_6X, 224, 22, 6, 1, LCD_ALIGN_LEFT, C_M6X, C_BLACK, "6X:%.0f", 6 * f);
    } else {
        field(F_F_1X, 112, 22, 7, 1, LCD_ALIGN_LEFT, C_M1X, C_BLACK, "1X:—");
        field(F_F_3X, 168, 22, 7, 1, LCD_ALIGN_LEFT, C_M3X, C_BLACK, "3X:—");
        field(F_F_6X, 224, 22, 6, 1, LCD_ALIGN_LEFT, C_M6X, C_BLACK, "6X:—");
    }
    if (s_plot_dirty) {
        /* Eksen etiketleri (sayfaya girişte silindi) */
        static const char *yl[4] = { "1", "10", "100", "1k" };
        for (int i = 0; i < 4; i++) {
            int y = PLOT_Y + db_to_row(20.0f * i) - 8;
            if (y < PLOT_Y) y = PLOT_Y;
            lcd_text(0, y, yl[i], C_GRAY, C_BLACK, 1, 3, LCD_ALIGN_RIGHT);
        }
        static const int fl[4] = { 0, 200, 400, 600 };
        for (int i = 0; i < 4; i++) {
            char b[8];
            snprintf(b, sizeof(b), "%d", fl[i]);
            int x = PLOT_X + (int)(fl[i] * PLOT_W / PLOT_FMAX) - (lcd_strlen(b) * 8) / 2;
            if (x < PLOT_X) x = PLOT_X;
            lcd_text(x, PLOT_Y + PLOT_H + 4, b, C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
        }
        lcd_text(296, PLOT_Y + PLOT_H + 4, "Hz", C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
        draw_plot();
        s_plot_dirty = false;
    }
}

/* ---------- SONUÇ (son tamamlanan ya da #ERR ile yarıda kalan tarama) ---------- */

#define SW_KICK_BELOW       45.0f       /* duty < 45: kalkış kademeleri (%40, %42.5), karara girmez */
#define RES_X               32
#define RES_Y               124
#define RES_W               280
#define RES_H               80
#define RES_RPM_MIN         3000.0f
#define RES_RPM_MAX         8000.0f
#define RES_DB_MAX          70.0f       /* 3162 mg */
#define C_REFX              RGB565(130, 60, 45)     /* sağlam üst sınır çizgileri (soluk) */
#define C_REFZ              RGB565(45, 75, 140)
#define C_EXCL              RGB565(200, 200, 120)

typedef enum { SW_EXCL = 0, SW_RPMBAD, SW_OK, SW_UNBAL } sw_cls_t;

static cmd_sweep_result_t *s_sw;        /* PSRAM kopyası */
static bool s_have_sw;
static uint32_t s_sw_seen;
static uint8_t s_sw_cls[CMD_SWEEP_MAX_STEPS];
static int s_sw_neval, s_sw_nunbal, s_sw_imax, s_sw_nrpmbad;
static float s_sw_rmax;                 /* değerlendirilen kademelerde en yüksek oran */
static char s_sw_imax_ax;

static void sw_classify(void)
{
    s_sw_neval = s_sw_nunbal = s_sw_nrpmbad = 0;
    s_sw_imax = -1;
    s_sw_rmax = -1.0f;
    float best = -1.0f;
    float rpm_ref = 0.0f;               /* son geçerli kademenin RPM'i */
    for (int k = 0; k < s_sw->n; k++) {
        const float x = s_sw->x1[k], z = s_sw->z1[k], rpm = s_sw->rpm[k];
        s_sw_cls[k] = SW_EXCL;
        /* RPM makullük: duty arttığı halde RPM son geçerli kademeden >%15 düştüyse
         * RPM (dolayısıyla 1X frekansı) güvenilmez; kademe hariç, referans güncellenmez */
        float lo, hi, mid;
        const bool out_of_range = ui_rpm_range(s_sw->duty[k], &lo, &hi, &mid) && (rpm < lo || rpm > hi);
        if (out_of_range || (k > 0 && s_sw->duty[k] > s_sw->duty[k - 1] && rpm_ref > 0.0f &&
                             rpm < (1.0f - UI_RPM_DROP_FRAC) * rpm_ref)) {
            s_sw_cls[k] = SW_RPMBAD;
            s_sw_nrpmbad++;
            continue;
        }
        if (rpm > 0.0f) rpm_ref = rpm;
        if (x > best) { best = x; s_sw_imax = k; s_sw_imax_ax = 'X'; }
        if (z > best) { best = z; s_sw_imax = k; s_sw_imax_ax = 'Z'; }
        if (x < 0.0f || z < 0.0f || rpm <= 0.0f) continue;
        if (s_sw->duty[k] < SW_KICK_BELOW) continue;
        if (rpm < REF_RPM_MIN || rpm > REF_RPM_MAX) continue;
        const float rx = x / ref_interp(ref_x1x, rpm);
        const float rz = z / ref_interp(ref_z1x, rpm);
        const float r = rx > rz ? rx : rz;
        s_sw_cls[k] = (r > UI_UNBAL_RATIO) ? SW_UNBAL : SW_OK;
        if (r > s_sw_rmax) s_sw_rmax = r;
        s_sw_neval++;
        if (s_sw_cls[k] == SW_UNBAL) s_sw_nunbal++;
    }
}

/* Yeni tamamlanmış tarama varsa al; true: yeni sonuç */
static bool poll_sweep(void)
{
    const uint32_t id = cmd_sweep_result_id();
    if (id == 0 || id == s_sw_seen) return false;
    if (!cmd_get_sweep_result(s_sw)) return false;
    s_sw_seen = id;
    s_have_sw = true;
    sw_classify();
    s_sw_dirty = true;
    return true;
}

#define RES_MAXPTS (2 * CMD_SWEEP_MAX_STEPS)
typedef struct {
    int16_t refx[RES_W], refz[RES_W];   /* çizgi satırı, -1 = yok */
    int16_t px[RES_MAXPTS], py[RES_MAXPTS];
    uint16_t col[RES_MAXPTS];
    uint8_t shape[RES_MAXPTS];          /* 0 = dolu kare (X), 1 = artı (Z), 2 = boş kare (hariç) */
    int npts;
} res_ctx_t;

static res_ctx_t s_rc;

static int res_row(float mg)
{
    float db = 20.0f * log10f(mg > 1e-3f ? mg : 1e-3f);
    float r = (RES_DB_MAX - db) * RES_H / RES_DB_MAX;
    if (r < 0) r = 0;
    if (r > RES_H - 1) r = RES_H - 1;
    return (int)r;
}

static int res_col(float rpm)
{
    return (int)lroundf((rpm - RES_RPM_MIN) * (RES_W - 1) / (RES_RPM_MAX - RES_RPM_MIN));
}

static void res_fn(void *vctx, uint16_t *buf, int y0, int rows, int w)
{
    const res_ctx_t *c = vctx;
    static int grid[4] = { -1 };
    if (grid[0] < 0) for (int i = 0; i < 4; i++) grid[i] = res_row(powf(10.0f, i));
    for (int r = 0; r < rows; r++) {
        const int y = y0 + r;
        const bool is_grid = (y == grid[0] || y == grid[1] || y == grid[2] || y == grid[3]);
        uint16_t *line = buf + r * w;
        for (int x = 0; x < w; x++) {
            uint16_t col = (is_grid || x == 0 || y == RES_H - 1) ? C_DGRAY : C_BLACK;
            const int xn = (x + 1 < w) ? x + 1 : x;
            for (int k = 0; k < 2; k++) {
                const int16_t *ref = k ? c->refz : c->refx;
                int a = ref[x], b = ref[xn];
                if (a < 0) continue;
                if (b < 0) b = a;
                int lo = a < b ? a : b, hi = a < b ? b : a;
                if (hi > lo) hi--;              /* komşu sütuna kadar dikey birleştirme */
                if (y >= lo && y <= hi) col = k ? C_REFZ : C_REFX;
            }
            line[x] = col;
        }
        for (int i = 0; i < c->npts; i++) {
            const int dy = y - c->py[i];
            if (dy < -2 || dy > 2) continue;
            for (int dx = -2; dx <= 2; dx++) {
                const int x = c->px[i] + dx;
                if (x < 0 || x >= w) continue;
                if (c->shape[i] == 1 && dx != 0 && dy != 0) continue;   /* artı */
                if (c->shape[i] == 2 && dx > -2 && dx < 2 && dy > -2 && dy < 2) continue;   /* boş kare */
                line[x] = c->col[i];
            }
        }
    }
}

static void draw_res_plot(void)
{
    res_ctx_t *c = &s_rc;
    for (int x = 0; x < RES_W; x++) {
        const float rpm = RES_RPM_MIN + x * (RES_RPM_MAX - RES_RPM_MIN) / (RES_W - 1);
        if (rpm < REF_RPM_MIN || rpm > REF_RPM_MAX) {
            c->refx[x] = c->refz[x] = -1;
        } else {
            c->refx[x] = (int16_t)res_row(ref_interp(ref_x1x, rpm));
            c->refz[x] = (int16_t)res_row(ref_interp(ref_z1x, rpm));
        }
    }
    c->npts = 0;
    if (s_have_sw) {
        for (int k = 0; k < s_sw->n && c->npts + 2 <= RES_MAXPTS; k++) {
            const int x = res_col(s_sw->rpm[k]);
            if (x < 0 || x >= RES_W) continue;
            const bool ex = (s_sw_cls[k] == SW_EXCL || s_sw_cls[k] == SW_RPMBAD);
            if (s_sw->z1[k] >= 0.0f) {
                c->px[c->npts] = x; c->py[c->npts] = res_row(s_sw->z1[k]);
                c->col[c->npts] = ex ? C_EXCL : s_axis_col[2]; c->shape[c->npts++] = ex ? 2 : 1;
            }
            if (s_sw->x1[k] >= 0.0f) {
                c->px[c->npts] = x; c->py[c->npts] = res_row(s_sw->x1[k]);
                c->col[c->npts] = ex ? C_EXCL : s_axis_col[0]; c->shape[c->npts++] = ex ? 2 : 0;
            }
        }
    }
    lcd_render(RES_X, RES_Y, RES_W, RES_H, res_fn, c);

    /* Eksen etiketleri ve gösterge */
    static const char *yl[4] = { "1", "10", "100", "1k" };
    for (int i = 0; i < 4; i++) {
        int y = RES_Y + res_row(powf(10.0f, i)) - 8;
        if (y < RES_Y) y = RES_Y;
        if (y > RES_Y + RES_H - 16) y = RES_Y + RES_H - 16;
        lcd_text(0, y, yl[i], C_GRAY, C_BLACK, 1, 3, LCD_ALIGN_RIGHT);
    }
    for (int v = 4000; v <= 8000; v += 1000) {
        char b[8];
        snprintf(b, sizeof(b), "%d", v);
        int x = RES_X + res_col((float)v) - 16;
        if (x + 32 > LCD_W) x = LCD_W - 32;
        lcd_text(x, RES_Y + RES_H + 2, b, C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
    }
    lcd_text(0, RES_Y + RES_H + 2, "RPM", C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
    lcd_text(0, RES_Y - 18, "1X (mg)", C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
    /* Gösterge: X ■  Z +  hariç □ */
    lcd_text(128, RES_Y - 18, "X ■", s_axis_col[0], C_BLACK, 1, 0, LCD_ALIGN_LEFT);
    lcd_text(168, RES_Y - 18, "Z +", s_axis_col[2], C_BLACK, 1, 0, LCD_ALIGN_LEFT);
    lcd_text(208, RES_Y - 18, "hariç □", C_EXCL, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
    lcd_text(0, RES_Y + RES_H + 20, "çizgi: sağlam üst sınır", C_GRAY, C_BLACK, 1, 0, LCD_ALIGN_LEFT);
}

static void update_res(void)
{
    if (!s_have_sw) {
        field(F_R_L1, 0, 38, 40, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK, " Henüz tamamlanmış tarama yok");
        field(F_R_L2, 0, 54, 40, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK, " KONTROL > TARAMA BAŞLAT");
        field(F_R_DEC, 8, 72, 19, 2, LCD_ALIGN_CENTER, C_GRAY, C_DGRAY, "—");
        field(F_R_STAT, 0, 22, 40, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK, " ");
        field(F_R_RPMBAD, 192, 224, 16, 1, LCD_ALIGN_RIGHT, C_GRAY, C_BLACK, " ");
    } else {
        if (s_sw->partial) {
            field(F_R_STAT, 0, 22, 40, 1, LCD_ALIGN_CENTER, C_WHITE, C_RED,
                  "TARAMA YARIDA KALDI (%d/%d kademe)", s_sw->n, s_sw->n_planned);
        } else {
            field(F_R_STAT, 0, 22, 40, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK,
                  " Tarama tamam: %d kademe", s_sw->n);
        }
        if (s_sw_nrpmbad > 0) {
            field(F_R_RPMBAD, 192, 224, 16, 1, LCD_ALIGN_RIGHT, C_YELLOW, C_BLACK,
                  "RPM geçersiz: %d", s_sw_nrpmbad);
        } else {
            field(F_R_RPMBAD, 192, 224, 16, 1, LCD_ALIGN_RIGHT, C_GRAY, C_BLACK, " ");
        }
        const int k = s_sw_imax;
        if (k >= 0) {
            const float v = (s_sw_imax_ax == 'X') ? s_sw->x1[k] : s_sw->z1[k];
            field(F_R_L1, 0, 38, 40, 1, LCD_ALIGN_LEFT, C_WHITE, C_BLACK,
                  " Maks 1X: %c %.0f mg  %.0f RPM  %%%.1f", s_sw_imax_ax, v, s_sw->rpm[k], s_sw->duty[k]);
        }
        if (s_sw_rmax >= 0.0f) {
            field(F_R_L2, 0, 54, 40, 1, LCD_ALIGN_LEFT, C_WHITE, C_BLACK,
                  " ORAN>%.0f: %d/%d hariç %d  Maks ORAN %.1fx", UI_UNBAL_RATIO, s_sw_nunbal,
                  s_sw_neval, s_sw->n - s_sw_neval, s_sw_rmax);
        } else {
            field(F_R_L2, 0, 54, 40, 1, LCD_ALIGN_LEFT, C_WHITE, C_BLACK,
                  " ORAN>%.0f: %d/%d hariç %d", UI_UNBAL_RATIO, s_sw_nunbal, s_sw_neval,
                  s_sw->n - s_sw_neval);
        }
        if (s_sw_neval == 0) {
            field(F_R_DEC, 8, 72, 19, 2, LCD_ALIGN_CENTER, C_GRAY, C_DGRAY, "TARAMA: —");
        } else if (2 * s_sw_nunbal > s_sw_neval) {
            field(F_R_DEC, 8, 72, 19, 2, LCD_ALIGN_CENTER, C_WHITE, C_RED, "TARAMA: DENGESİZ");
        } else {
            field(F_R_DEC, 8, 72, 19, 2, LCD_ALIGN_CENTER, C_WHITE, C_GREEN, "TARAMA: NORMAL");
        }
    }
    if (s_sw_dirty) {
        draw_res_plot();
        s_sw_dirty = false;
    }
}

/* ---------- KONTROL ---------- */

static void item(int id, int pos, int y, bool enabled, bool editing, const char *txt)
{
    const bool sel = (s_pos == pos);
    uint16_t fg = enabled ? C_WHITE : C_GRAY;
    uint16_t bg = sel ? C_BLUE : C_BLACK;
    if (editing) { fg = C_BLACK; bg = C_YELLOW; }
    field(id, 8, y, 19, 2, LCD_ALIGN_LEFT, fg, bg, "%s%s", sel ? ">" : " ", txt);
}

static void update_ctrl(void)
{
    cmd_progress_t p;
    cmd_get_progress(&p);
    const int duty = motor_get_target_percent();
    const float rpm = rpm_get();
    char b[40];

    if (s_edit) snprintf(b, sizeof(b), "DUTY  < %%%d >", s_set_duty);
    else snprintf(b, sizeof(b), "DUTY    %%%d", s_set_duty);
    item(F_C_DUTY, POS_K_DUTY, 30, true, s_edit, b);

    if (p.busy) item(F_C_MOTOR, POS_K_MOTOR, 74, false, false, "MOTOR (MEŞGUL)");
    else if (s_kick) item(F_C_MOTOR, POS_K_MOTOR, 74, true, false, "KALKIŞ... DURDUR");
    else if (duty > 0) item(F_C_MOTOR, POS_K_MOTOR, 74, true, false, "MOTORU DURDUR");
    else item(F_C_MOTOR, POS_K_MOTOR, 74, s_set_duty > 0, false, "MOTORU ÇALIŞTIR");

    if (p.sweep) item(F_C_SWEEP, POS_K_SWEEP, 118, true, false, "TARAMAYI DURDUR");
    else if (p.busy) item(F_C_SWEEP, POS_K_SWEEP, 118, false, false, "TARAMA (MEŞGUL)");
    else item(F_C_SWEEP, POS_K_SWEEP, 118, true, false, "TARAMA BAŞLAT");

    /* Bilgi satırları */
    if (p.sweep) {
        if (p.step < 0) {
            field(F_C_INFO, 8, 160, 38, 1, LCD_ALIGN_LEFT, C_YELLOW, C_BLACK, "Tarama: kalkış tekmesi");
        } else {
            field(F_C_INFO, 8, 160, 38, 1, LCD_ALIGN_LEFT, C_YELLOW, C_BLACK,
                  "Kademe %d/%d  duty %%%.1f  %.0f RPM", p.step + 1, p.nsteps, p.duty, rpm);
        }
        field(F_C_INFO2, 8, 202, 38, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK, "Veri seri porta (#STEP/#SPEC)");
    } else if (duty > 0) {
        field(F_C_INFO, 8, 160, 38, 1, LCD_ALIGN_LEFT, C_GREEN, C_BLACK, "Çalışıyor %%%d  %.0f RPM", duty, rpm);
        field(F_C_INFO2, 8, 202, 38, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK, "%lu s sonra otomatik durur",
              (unsigned long)((motor_get_remaining_ms() + 999) / 1000));
    } else {
        field(F_C_INFO, 8, 160, 38, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK, "Motor kapalı");
        field(F_C_INFO2, 8, 202, 38, 1, LCD_ALIGN_LEFT, C_GRAY, C_BLACK, "%s",
              p.busy ? "Seri port işi sürüyor" : "Tarama: %40-90 adım 2.5, ~3 dk");
    }

    /* İlerleme çubuğu */
    int px = 0;
    if (p.sweep && p.nsteps > 0 && p.step >= 0) px = (p.step + 1) * 300 / p.nsteps;
    if (!p.sweep) px = -2;              /* çubuk yok */
    if (px != s_prog_px) {
        if (px < 0) {
            lcd_fill(8, 180, 304, 14, C_BLACK);
        } else {
            lcd_fill(8, 180, 304, 14, C_DGRAY);
            if (px > 0) lcd_fill(10, 182, px, 10, C_YELLOW);
        }
        s_prog_px = px;
    }
}

/* ---------- Olaylar ---------- */

static void on_event(const ui_ev_t *ev)
{
    switch (ev->type) {
    case UI_EV_K0:
        /* Motor giriş görevinde zaten durduruldu */
        kick_cancel();
        s_edit = false;
        s_estop_until = esp_timer_get_time() + (int64_t)ESTOP_BANNER_MS * 1000;
        break;

    case UI_EV_ROT:
        if (s_edit) {
            int d = s_set_duty + ev->val * DUTY_STEP;
            if (d < 0) d = 0;
            if (d > 100) d = 100;
            if (d == s_set_duty) break;
            s_set_duty = d;
            if (s_kick) {
                s_kick_target = d;
                if (d == 0) { kick_cancel(); motor_stop(); }
            } else if (!cmd_is_busy() && motor_get_target_percent() != 0) {
                motor_set_duty(d);      /* çalışırken canlı (0 → durur) */
            }
        } else {
            int p = (s_pos + ev->val) % POS_COUNT;
            if (p < 0) p += POS_COUNT;
            s_pos = p;
        }
        break;

    case UI_EV_PUSH:
        switch (s_pos) {
        case POS_FFT:
            s_axis = (s_axis + 1) % FFT_AXIS_COUNT;
            s_plot_dirty = true;
            break;
        case POS_K_DUTY:
            s_edit = !s_edit;
            break;
        case POS_K_MOTOR:
            motor_toggle();
            break;
        case POS_K_SWEEP: {
            cmd_progress_t p;
            cmd_get_progress(&p);
            if (p.sweep) {
                cmd_abort("UI");
            } else if (!p.busy) {
                kick_cancel();
                cmd_start_sweep_default();
            }
            break;
        }
        default:
            break;
        }
        break;
    }
}

static void ui_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    while (true) {
        ui_ev_t ev;
        TickType_t now_t = xTaskGetTickCount();
        TickType_t period = pdMS_TO_TICKS(LOOP_MS);
        TickType_t wait = (now_t - last < period) ? period - (now_t - last) : 0;
        bool got = ui_input_get(&ev, wait);
        const int64_t t0 = esp_timer_get_time();
        while (got) {
            on_event(&ev);
            got = ui_input_get(&ev, 0);
        }
        if (xTaskGetTickCount() - last < period) continue;   /* olay geldi; süre dolmadı */
        last = xTaskGetTickCount();

        if (s_lcd_test) {
            static const uint16_t cols[3] = { C_RED, C_GREEN, RGB565(0, 0, 255) };
            static const char *names[3] = { "KIRMIZI", "YESIL", "MAVI" };
            for (int i = 0; i < 3; i++) {
                lcd_fill(0, 0, LCD_W, LCD_H, cols[i]);
                ESP_LOGI(TAG, "LCD test: %s", names[i]);
                vTaskDelay(pdMS_TO_TICKS(2000));
            }
            s_lcd_test = false;
            s_drawn_page = -1;          /* sayfayı yeniden çiz */
        }

        kick_tick();
        poll_fft();
        if (poll_sweep()) {
            s_edit = false;
            s_pos = POS_RES;            /* tarama bitti: SONUÇ sayfasını aç */
            if (s_drawn_page == PAGE_RES) s_drawn_page = -1;
        }

        const page_t pg = page_of(s_pos);
        if ((int)pg != s_drawn_page) enter_page(pg);
        draw_header(pg);
        if (pg == PAGE_DASH) update_dash();
        else if (pg == PAGE_FFT) update_fft();
        else if (pg == PAGE_RES) update_res();
        else update_ctrl();

        const uint32_t ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
        if (ms > s_stats.max_loop_ms) s_stats.max_loop_ms = ms;
        s_stats.frames++;
    }
}

void ui_get_stats(ui_stats_t *out)
{
    *out = s_stats;
    lcd_get_stats(&out->lcd_pixels, &out->lcd_busy_ms);
}

esp_err_t ui_init(void)
{
    s_res = heap_caps_malloc(sizeof(fft_result_t), MALLOC_CAP_SPIRAM);
    ESP_RETURN_ON_FALSE(s_res, ESP_ERR_NO_MEM, TAG, "sonuc tamponu");
    s_sw = heap_caps_malloc(sizeof(cmd_sweep_result_t), MALLOC_CAP_SPIRAM);
    ESP_RETURN_ON_FALSE(s_sw, ESP_ERR_NO_MEM, TAG, "tarama sonucu");
    votes_reset();
    /* Giriş (K0 acil dur) LCD'den bağımsız: LCD kurulamasa da çalışsın */
    ESP_RETURN_ON_ERROR(ui_input_init(), TAG, "giris");
    ESP_RETURN_ON_ERROR(lcd_init(), TAG, "lcd");
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(ui_task, "ui", TASK_STACK, NULL,
                                                UI_TASK_PRIO, NULL, UI_TASK_CORE) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "gorev");
    ESP_LOGI(TAG, "UI hazir (core %d, oncelik %d)", UI_TASK_CORE, UI_TASK_PRIO);
    return ESP_OK;
}

void ui_request_lcd_test(void)
{
    s_lcd_test = true;
}
