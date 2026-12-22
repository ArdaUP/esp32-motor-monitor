/*
 * ADXL345 sürücüsü - bkz. adxl345.h
 *
 * Akış:
 *   INT1 (watermark, aktif yüksek) yükselen kenar → GPIO ISR → görev bildirimi
 *   → görev INT_SOURCE (overrun) ve FIFO_STATUS okur → kayıt sayısı kadar
 *     6 baytlık çoklu okuma (DATAX0..DATAZ1) → örnekler aktif tampona.
 *
 * Datasheet notları:
 *   - SPI > 1.5 MHz'de, veri kayıtları okunduktan sonra FIFO'nun bir sonraki
 *     değeri kaydırması için CS kalktıktan sonra yeni FIFO/FIFO_STATUS okumasına
 *     kadar toplam >= 5 us gerekir. Her örnek ayrı bir işlem (CS yükselir) ve
 *     ardından 5 us bekleme yapılır.
 *   - FIFO modlarında OVERRUN biti FIFO dolduğunda (32 kayıt) set olur, FIFO
 *     okununca temizlenir. Bu yüzden INT_SOURCE, FIFO okunmadan ÖNCE okunur.
 *     Stream modunda FIFO doluyken gelen her yeni örnek en eskisinin üzerine
 *     yazar; sayaç "veri kaybı olayı" sayısıdır, kaybolan örnek sayısı değil.
 *   - ESP32 resetlenince ADXL345 resetlenmez (ölçüm modunda, FIFO dolu ve INT1
 *     yüksek kalmış olabilir). Kurulum önce standby + FIFO bypass ile temizler.
 *
 * Gerçek ODR ölçümü: ISR her watermark kenarında zamanı (esp_timer) ve o ana
 * kadar okunmuş örnek sayısını kaydeder. Kenar, FIFO'daki kayıt sayısı
 * watermark'a ulaştığı anda (yani yeni bir örnek geldiği anda) oluştuğu için
 * "okunan + watermark" o andaki üretilen örnek sayısıdır; iki kenar arasındaki
 * fark watermark'tan bağımsızdır. Hata ISR gecikmesi (us) ve ±1 örnek
 * mertebesindedir: 10 sn pencerede ~1e-4. Overrun veya kesme zaman aşımı
 * olursa pencere geçersiz sayılıp yeniden başlatılır.
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "esp_check.h"
#include "adxl345.h"

/* Kayıtlar */
#define REG_DEVID           0x00
#define REG_BW_RATE         0x2C
#define REG_POWER_CTL       0x2D
#define REG_INT_ENABLE      0x2E
#define REG_INT_MAP         0x2F
#define REG_INT_SOURCE      0x30
#define REG_DATA_FORMAT     0x31
#define REG_DATAX0          0x32
#define REG_FIFO_CTL        0x38
#define REG_FIFO_STATUS     0x39

#define DEVID_VALUE         0xE5
#define SPI_READ            0x80
#define SPI_MB              0x40

#define BW_RATE_1600HZ      0x0E            /* LOW_POWER=0, rate kodu 1110 */
#define POWER_CTL_MEASURE   0x08
#define DATA_FORMAT_VAL     0x0B            /* SPI=0 (4 telli), INT_INVERT=0 (aktif yüksek),
                                               FULL_RES=1, JUSTIFY=0, RANGE=11 (±16 g) */
#define INT_WATERMARK       0x02
#define INT_OVERRUN         0x01
#define FIFO_MODE_STREAM    0x80            /* bit 5 trigger=0 → INT1, bit 4:0 samples */
#define FIFO_ENTRIES_MASK   0x3F

#define FIFO_POP_DELAY_US   5
#define INT_WAIT_MS         100             /* 16 örnek = 10 ms; bu sürede kesme yoksa yedek okuma */
#define ODR_WINDOW_US       10000000LL      /* 10 sn */
#define DEVID_RETRY_MS      1000

#define TASK_PRIO           (configMAX_PRIORITIES - 2)
#define TASK_CORE           1
#define TASK_STACK          4096

static const char *TAG = "adxl345";

typedef struct {
    int16_t x[ADXL345_BLOCK_LEN];
    int16_t y[ADXL345_BLOCK_LEN];
    int16_t z[ADXL345_BLOCK_LEN];
} sample_buf_t;

typedef struct {
    int idx;
    uint32_t seq;
    uint32_t overruns;
    int64_t t_start_us;
} full_msg_t;

static sample_buf_t s_buf[2];
static QueueHandle_t s_free_q;              /* örneklemeye hazır tampon indeksleri */
static QueueHandle_t s_full_q;              /* işlemeye hazır bloklar */

static spi_device_handle_t s_dev;
static TaskHandle_t s_task;

/* ISR ↔ görev (ikisi de core 1) */
static portMUX_TYPE s_isr_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_read_count;      /* okunan örnek (32 bit: ISR'de yırtılmasın) */
static volatile int64_t s_edge_time_us;
static volatile uint32_t s_edge_read;

/* İstatistik (görev yazar, diğer çekirdek okur) */
static portMUX_TYPE s_stats_mux = portMUX_INITIALIZER_UNLOCKED;
static adxl345_stats_t s_stats;

/* Örnekleme görevine özel durum */
static int s_cur;
static int s_pos;
static uint32_t s_seq;
static uint32_t s_blk_ovr_start;            /* bloğun ilk örneğindeki overrun sayacı */
static int64_t s_blk_t0;                    /* bloğun ilk örneğinin okunma zamanı */
static bool s_win_valid;
static int64_t s_win_t0;
static uint32_t s_win_n0;

/* ---------- SPI ---------- */

static esp_err_t xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_polling_transmit(s_dev, &t);
}

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg & 0x3F, val };
    return xfer(tx, NULL, sizeof(tx));
}

static uint8_t reg_read(uint8_t reg)
{
    uint8_t tx[2] = { SPI_READ | (reg & 0x3F), 0 };
    uint8_t rx[2] = { 0 };
    if (xfer(tx, rx, sizeof(tx)) != ESP_OK) {
        return 0;
    }
    return rx[1];
}

static esp_err_t read_xyz(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t tx[7] = { SPI_READ | SPI_MB | REG_DATAX0 };
    uint8_t rx[7] = { 0 };
    esp_err_t err = xfer(tx, rx, sizeof(tx));
    /* FULL_RES, JUSTIFY=0: sağa yaslı, işaret genişletilmiş, little endian */
    *x = (int16_t)(rx[1] | (rx[2] << 8));
    *y = (int16_t)(rx[3] | (rx[4] << 8));
    *z = (int16_t)(rx[5] | (rx[6] << 8));
    return err;
}

/* ---------- Tampon yönetimi ---------- */

static void push_sample(int16_t x, int16_t y, int16_t z)
{
    sample_buf_t *b = &s_buf[s_cur];
    if (s_pos == 0) {
        /* overrun_count'u yalnızca bu görev yazar: kilitsiz okunabilir */
        s_blk_ovr_start = s_stats.overrun_count;
        s_blk_t0 = esp_timer_get_time();
    }
    b->x[s_pos] = x;
    b->y[s_pos] = y;
    b->z[s_pos] = z;

    if (++s_pos < ADXL345_BLOCK_LEN) {
        return;
    }
    s_pos = 0;

    int next;
    if (xQueueReceive(s_free_q, &next, 0) == pdTRUE) {
        full_msg_t msg = { .idx = s_cur, .seq = s_seq,
                           .overruns = s_stats.overrun_count - s_blk_ovr_start,
                           .t_start_us = s_blk_t0 };
        xQueueSend(s_full_q, &msg, 0);      /* 2 tampon, kuyruk 2: dolmaz */
        s_cur = next;
    } else {
        /* İşleme tarafı diğer tamponu hâlâ tutuyor: bu bloğu at, aynı tampona devam */
        portENTER_CRITICAL(&s_stats_mux);
        s_stats.dropped_blocks++;
        portEXIT_CRITICAL(&s_stats_mux);
    }
    s_seq++;
}

/* ---------- FIFO okuma ---------- */

static void drain_fifo(void)
{
    for (int pass = 0; pass < 8; pass++) {
        uint8_t src = reg_read(REG_INT_SOURCE);     /* FIFO okumadan önce: overrun */
        if (src & INT_OVERRUN) {
            s_win_valid = false;
            portENTER_CRITICAL(&s_stats_mux);
            s_stats.overrun_count++;
            portEXIT_CRITICAL(&s_stats_mux);
        }

        int n = reg_read(REG_FIFO_STATUS) & FIFO_ENTRIES_MASK;
        /* İlk geçişte ne varsa oku; sonrakilerde sadece hâlâ watermark üstündeyse
         * (aksi halde INT1 yüksek kalır ve yeni yükselen kenar gelmez) */
        if (pass > 0 && n < ADXL345_FIFO_WATERMARK) {
            break;
        }
        for (int i = 0; i < n; i++) {
            int16_t x, y, z;
            if (read_xyz(&x, &y, &z) != ESP_OK) {
                ESP_LOGE(TAG, "SPI okuma hatasi");
                return;
            }
            esp_rom_delay_us(FIFO_POP_DELAY_US);
            push_sample(x, y, z);
            s_read_count++;                         /* 32 bit tek yazım, ISR ile aynı çekirdek */
        }
    }
}

/* ---------- Kesme ---------- */

static void int1_isr(void *arg)
{
    portENTER_CRITICAL_ISR(&s_isr_mux);
    s_edge_time_us = esp_timer_get_time();
    s_edge_read = s_read_count;
    portEXIT_CRITICAL_ISR(&s_isr_mux);

    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &hp);
    portYIELD_FROM_ISR(hp);
}

/* ---------- ODR ölçümü ---------- */

static void odr_update_on_edge(void)
{
    portENTER_CRITICAL(&s_isr_mux);
    int64_t t = s_edge_time_us;
    uint32_t n = s_edge_read;
    portEXIT_CRITICAL(&s_isr_mux);

    if (!s_win_valid) {
        s_win_t0 = t;
        s_win_n0 = n;
        s_win_valid = true;
        return;
    }
    int64_t dt = t - s_win_t0;
    if (dt >= ODR_WINDOW_US) {
        float hz = (float)((double)(uint32_t)(n - s_win_n0) * 1e6 / (double)dt);
        portENTER_CRITICAL(&s_stats_mux);
        s_stats.odr_measured_hz = hz;
        s_stats.odr_windows++;
        portEXIT_CRITICAL(&s_stats_mux);
        s_win_t0 = t;
        s_win_n0 = n;
    }
}

/* ---------- Kurulum ---------- */

static esp_err_t spi_setup(void)
{
    const spi_bus_config_t bus = {
        .mosi_io_num = ADXL345_PIN_MOSI,
        .miso_io_num = ADXL345_PIN_MISO,
        .sclk_io_num = ADXL345_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16,
        .isr_cpu_id = ESP_INTR_CPU_AFFINITY_1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED), TAG, "spi bus");

    const spi_device_interface_config_t dev = {
        .mode = 3,                          /* CPOL=1, CPHA=1 */
        .clock_speed_hz = ADXL345_SPI_HZ,
        .spics_io_num = ADXL345_PIN_CS,
        .queue_size = 1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(SPI2_HOST, &dev, &s_dev), TAG, "spi device");
    /* Bus'ta tek cihaz var: kalıcı olarak tut, her işlemde kilit maliyeti olmasın */
    ESP_RETURN_ON_ERROR(spi_device_acquire_bus(s_dev, portMAX_DELAY), TAG, "acquire bus");
    return ESP_OK;
}

static void wait_for_devid(void)
{
    while (true) {
        uint8_t id = reg_read(REG_DEVID);
        if (id == DEVID_VALUE) {
            ESP_LOGI(TAG, "DEVID 0x%02X OK", id);
            return;
        }
        ESP_LOGE(TAG, "DEVID 0x%02X (beklenen 0x%02X), %d ms sonra tekrar denenecek",
                 id, DEVID_VALUE, DEVID_RETRY_MS);
        vTaskDelay(pdMS_TO_TICKS(DEVID_RETRY_MS));
    }
}

static esp_err_t sensor_config(void)
{
    /* Önceki çalışmadan kalan durumu temizle: standby, kesmeler kapalı, FIFO boşalt */
    reg_write(REG_POWER_CTL, 0x00);
    reg_write(REG_INT_ENABLE, 0x00);
    reg_write(REG_FIFO_CTL, 0x00);          /* bypass → FIFO temizlenir */

    reg_write(REG_DATA_FORMAT, DATA_FORMAT_VAL);
    reg_write(REG_BW_RATE, BW_RATE_1600HZ);
    reg_write(REG_INT_MAP, 0x00);           /* tüm kesmeler INT1 */
    reg_write(REG_FIFO_CTL, FIFO_MODE_STREAM | ADXL345_FIFO_WATERMARK);

    /* Geri okuyarak doğrula */
    const struct { uint8_t reg, val; const char *name; } chk[] = {
        { REG_DATA_FORMAT, DATA_FORMAT_VAL, "DATA_FORMAT" },
        { REG_BW_RATE, BW_RATE_1600HZ, "BW_RATE" },
        { REG_FIFO_CTL, FIFO_MODE_STREAM | ADXL345_FIFO_WATERMARK, "FIFO_CTL" },
    };
    for (size_t i = 0; i < sizeof(chk) / sizeof(chk[0]); i++) {
        uint8_t v = reg_read(chk[i].reg);
        if (v != chk[i].val) {
            ESP_LOGE(TAG, "%s = 0x%02X, beklenen 0x%02X", chk[i].name, v, chk[i].val);
            return ESP_FAIL;
        }
    }
    return ESP_OK;
}

static esp_err_t int_setup(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << ADXL345_PIN_INT1,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,   /* sensör yoksa pin yüzmesin */
        .intr_type = GPIO_INTR_POSEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&cfg), TAG, "int gpio");
    /* Bu görev core 1'de: ISR servisi de core 1'e kurulur */
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    return gpio_isr_handler_add(ADXL345_PIN_INT1, int1_isr, NULL);
}

/* ---------- Görev ---------- */

static void sampling_task(void *arg)
{
    if (spi_setup() != ESP_OK) {
        ESP_LOGE(TAG, "SPI kurulamadi, ornekleme yok");
        vTaskDelete(NULL);
    }

    while (true) {
        wait_for_devid();
        if (sensor_config() == ESP_OK) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(DEVID_RETRY_MS));
    }

    xQueueReceive(s_free_q, &s_cur, 0);
    s_pos = 0;

    if (int_setup() != ESP_OK) {
        ESP_LOGE(TAG, "INT1 kesmesi kurulamadi, ornekleme yok");
        vTaskDelete(NULL);
    }
    reg_write(REG_INT_ENABLE, INT_WATERMARK);
    reg_write(REG_POWER_CTL, POWER_CTL_MEASURE);

    ESP_LOGI(TAG, "Ornekleme basladi: %.0f Hz nominal, +-16 g FULL_RES, FIFO stream wm=%d, SPI %d MHz",
             ADXL345_ODR_NOMINAL_HZ, ADXL345_FIFO_WATERMARK, ADXL345_SPI_HZ / 1000000);

    while (true) {
        uint32_t got = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(INT_WAIT_MS));
        if (got) {
            odr_update_on_edge();
        } else {
            s_win_valid = false;
            portENTER_CRITICAL(&s_stats_mux);
            s_stats.int_timeouts++;
            portEXIT_CRITICAL(&s_stats_mux);
        }
        drain_fifo();
    }
}

/* ---------- Genel API ---------- */

esp_err_t adxl345_start(void)
{
    if (s_task) {
        return ESP_ERR_INVALID_STATE;
    }
    s_free_q = xQueueCreate(2, sizeof(int));
    s_full_q = xQueueCreate(2, sizeof(full_msg_t));
    if (!s_free_q || !s_full_q) {
        return ESP_ERR_NO_MEM;
    }
    for (int i = 0; i < 2; i++) {
        xQueueSend(s_free_q, &i, 0);
    }
    if (xTaskCreatePinnedToCore(sampling_task, "adxl345", TASK_STACK, NULL,
                                TASK_PRIO, &s_task, TASK_CORE) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool adxl345_get_block(adxl345_block_t *b, TickType_t wait)
{
    full_msg_t msg;
    if (s_full_q == NULL) {
        /* adxl345_start henüz çağrılmadı (fft_init önce çağrılabilir):
         * NULL kuyrukla xQueueReceive assert'e düşer. Kısa bekle, boş dön. */
        if (wait > 0) {
            TickType_t d = pdMS_TO_TICKS(10);
            vTaskDelay(wait < d ? wait : d);
        }
        return false;
    }
    if (xQueueReceive(s_full_q, &msg, wait) != pdTRUE) {
        return false;
    }
    b->x = s_buf[msg.idx].x;
    b->y = s_buf[msg.idx].y;
    b->z = s_buf[msg.idx].z;
    b->seq = msg.seq;
    b->overruns = msg.overruns;
    b->t_start_us = msg.t_start_us;
    b->buf_index = msg.idx;
    return true;
}

void adxl345_release_block(const adxl345_block_t *b)
{
    xQueueSend(s_free_q, &b->buf_index, 0);
}

void adxl345_get_stats(adxl345_stats_t *out)
{
    uint32_t n = s_read_count;
    portENTER_CRITICAL(&s_stats_mux);
    *out = s_stats;
    portEXIT_CRITICAL(&s_stats_mux);
    out->total_samples = n;
}
