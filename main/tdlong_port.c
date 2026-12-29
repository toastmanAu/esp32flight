/*
 * LilyGO T-Display-S3-Long: 3.4" 180x640 AXS15231B panel on QSPI.
 *
 * Replaces both waveshare_rgb_lcd_port.c and lvgl_port.c on this board. The
 * RGB boards scan a framebuffer out of PSRAM by themselves; this panel has
 * its own GRAM and has to be sent pixels, and it only addresses rows
 * reliably from the top of the frame, so every refresh pushes a full frame.
 *
 * LVGL draws the 640x180 landscape UI into one PSRAM framebuffer in direct
 * mode (only dirty areas are re-rendered). The flush rotates it into panel
 * order band by band through two small internal DMA buffers: one is on the
 * wire while the CPU fills the other.
 *
 * Two hardware revisions exist and are told apart on I2C at boot:
 *   - AXS15231B built-in touch at 0x3B, reset shared with the LCD
 *   - CST3530 touch at 0x58, own reset on GPIO2
 */
#include "sdkconfig.h"
#if defined(ESP_PLATFORM) && CONFIG_CANFLIGHT_BOARD_TDISPLAY_LONG

#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "lvgl_port.h"
#include "waveshare_rgb_lcd_port.h"

static const char *TAG = "tdlong";

#define PIN_CS      12
#define PIN_SCK     17
#define PIN_D0      13
#define PIN_D1      18
#define PIN_D2      21
#define PIN_D3      14
#define PIN_RST     16
#define PIN_BL      1
#define PIN_TP_RST  2      /* CST3530 revision only */
#define PIN_TP_INT  11
#define PIN_SDA     15
#define PIN_SCL     10

#define PANEL_W     180
#define PANEL_H     640
#define UI_W        LVGL_PORT_H_RES
#define UI_H        LVGL_PORT_V_RES
_Static_assert(UI_W == PANEL_H && UI_H == PANEL_W, "UI must be the rotated panel");

/* LilyGO: corruption was seen at 40 MHz */
#define LCD_SPI_HZ  (32 * 1000 * 1000)
#define BAND_ROWS   40
#define BAND_PX     (PANEL_W * BAND_ROWS)
_Static_assert(PANEL_H % BAND_ROWS == 0, "bands must tile the panel");

/* ---------- panel ---------- */

static spi_device_handle_t s_spi;
static uint16_t *s_fb;                     /* 640x180 landscape, PSRAM */
static uint16_t *s_band[2];                /* internal DMA */

static esp_err_t lcd_cmd(uint8_t cmd, const uint8_t *data, size_t len)
{
    spi_transaction_t t = {
        .cmd = 0x02,
        .addr = (uint32_t)cmd << 8,
        .length = len * 8,
        /* the driver rejects a data phase of zero bits */
        .flags = len > 0 ? SPI_TRANS_USE_TXDATA : 0,
    };
    if (len > sizeof(t.tx_data)) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (len > 0) {
        memcpy(t.tx_data, data, len);
    }
    gpio_set_level(PIN_CS, 0);
    esp_err_t err = spi_device_polling_transmit(s_spi, &t);
    gpio_set_level(PIN_CS, 1);
    return err;
}

static esp_err_t panel_init(void)
{
    const gpio_config_t out = {
        .pin_bit_mask = BIT64(PIN_CS) | BIT64(PIN_RST),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&out), TAG, "gpio");
    gpio_set_level(PIN_CS, 1);
    gpio_set_level(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(130));
    gpio_set_level(PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(130));
    gpio_set_level(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(300));

    const spi_bus_config_t bus = {
        .data0_io_num = PIN_D0,
        .data1_io_num = PIN_D1,
        .data2_io_num = PIN_D2,
        .data3_io_num = PIN_D3,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .sclk_io_num = PIN_SCK,
        .max_transfer_sz = BAND_PX * 2 + 8,
        .flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_QUAD,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "spi bus");
    /* CS by hand: one frame is a single memory write spanning many
     * transactions, with CS low throughout */
    const spi_device_interface_config_t dev = {
        .command_bits = 8,
        .address_bits = 24,
        .mode = 0,
        .clock_speed_hz = LCD_SPI_HZ,
        .spics_io_num = -1,
        .flags = SPI_DEVICE_HALFDUPLEX,
        .queue_size = 2,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(SPI2_HOST, &dev, &s_spi), TAG, "spi dev");

    /* the panel tables are in the controller's OTP: just cycle sleep */
    ESP_RETURN_ON_ERROR(lcd_cmd(0x28, NULL, 0), TAG, "display off");
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_RETURN_ON_ERROR(lcd_cmd(0x10, NULL, 0), TAG, "sleep in");
    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_RETURN_ON_ERROR(lcd_cmd(0x11, NULL, 0), TAG, "sleep out");
    vTaskDelay(pdMS_TO_TICKS(200));
    return lcd_cmd(0x29, NULL, 0);
}

/* Panel rows [row0, row0 + BAND_ROWS) out of the landscape framebuffer,
 * byte-swapped for the wire. Panel row = UI column. Reads walk along UI
 * rows so PSRAM cache lines are used whole. */
IRAM_ATTR static void rotate_band(uint16_t *dst, int row0)
{
#if CONFIG_CANFLIGHT_TDLONG_FLIP
    /* panel (px, py) = UI (639 - py, px) */
    const int ux_last = UI_W - 1 - row0;
    for (int uy = 0; uy < UI_H; uy++) {
        const uint16_t *src = s_fb + uy * UI_W + ux_last;
        uint16_t *d = dst + uy;
        for (int i = 0; i < BAND_ROWS; i++) {
            *d = __builtin_bswap16(*src--);
            d += PANEL_W;
        }
    }
#else
    /* panel (px, py) = UI (py, 179 - px) */
    for (int uy = 0; uy < UI_H; uy++) {
        const uint16_t *src = s_fb + uy * UI_W + row0;
        uint16_t *d = dst + (PANEL_W - 1 - uy);
        for (int i = 0; i < BAND_ROWS; i++) {
            *d = __builtin_bswap16(*src++);
            d += PANEL_W;
        }
    }
#endif
}

static esp_err_t panel_push(void)
{
    const uint8_t cols[4] = { 0, 0, (PANEL_W - 1) >> 8, (PANEL_W - 1) & 0xFF };
    const uint8_t rows[4] = { 0, 0, (PANEL_H - 1) >> 8, (PANEL_H - 1) & 0xFF };
    ESP_RETURN_ON_ERROR(lcd_cmd(0x2A, cols, 4), TAG, "caset");
    ESP_RETURN_ON_ERROR(lcd_cmd(0x2B, rows, 4), TAG, "raset");

    static spi_transaction_ext_t tr[2];
    const int bands = PANEL_H / BAND_ROWS;
    int in_flight = 0;
    esp_err_t err = ESP_OK;
    gpio_set_level(PIN_CS, 0);
    for (int i = 0; i < bands && err == ESP_OK; i++) {
        if (in_flight == 2) {
            /* the buffer about to be refilled is the oldest one queued */
            spi_transaction_t *done;
            err = spi_device_get_trans_result(s_spi, &done, portMAX_DELAY);
            in_flight--;
            if (err != ESP_OK) {
                break;
            }
        }
        uint16_t *buf = s_band[i & 1];
        rotate_band(buf, i * BAND_ROWS);
        spi_transaction_ext_t *t = &tr[i & 1];
        memset(t, 0, sizeof(*t));
        t->base.flags = SPI_TRANS_MODE_QIO;
        if (i == 0) {
            t->base.cmd = 0x32;
            t->base.addr = 0x002C00;
        } else {   /* continuation: data only */
            t->base.flags |= SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR |
                             SPI_TRANS_VARIABLE_DUMMY;
        }
        t->base.tx_buffer = buf;
        t->base.length = BAND_PX * 16;
        err = spi_device_queue_trans(s_spi, &t->base, portMAX_DELAY);
        if (err == ESP_OK) {
            in_flight++;
        }
    }
    while (in_flight > 0) {
        spi_transaction_t *done;
        esp_err_t e = spi_device_get_trans_result(s_spi, &done, portMAX_DELAY);
        if (err == ESP_OK) {
            err = e;
        }
        in_flight--;
    }
    gpio_set_level(PIN_CS, 1);
    return err;
}

/* ---------- touch ---------- */

#define AXS_ADDR  0x3B
#define CST_ADDR  0x58
#define PMU_ADDR  0x6A
#define I2C_TMO   pdMS_TO_TICKS(20)

typedef enum { TP_NONE, TP_AXS, TP_CST } tp_kind_t;
static tp_kind_t s_tp;
static TaskHandle_t s_tp_task;

static void IRAM_ATTR tp_isr(void *arg)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_tp_task, &woken);
    portYIELD_FROM_ISR(woken);
}

static bool i2c_present(uint8_t addr)
{
    uint8_t dummy;
    return i2c_master_read_from_device(I2C_MASTER_NUM, addr, &dummy, 1, I2C_TMO) == ESP_OK;
}

static esp_err_t cst_write(uint32_t reg)
{
    const uint8_t b[4] = { reg >> 24, reg >> 16, reg >> 8, reg };
    return i2c_master_write_to_device(I2C_MASTER_NUM, CST_ADDR, b, 4, I2C_TMO);
}

static bool cst_start(void)
{
    const gpio_config_t rst = {
        .pin_bit_mask = BIT64(PIN_TP_RST),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rst);
    gpio_set_level(PIN_TP_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_TP_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(60));

    /* the first access may only wake the chip's I2C block and be NAKed */
    cst_write(0xD0000400);
    vTaskDelay(pdMS_TO_TICKS(2));
    if (cst_write(0xD0000400) != ESP_OK) {
        gpio_reset_pin(PIN_TP_RST);   /* not our chip: let go of the pin */
        return false;
    }
    cst_write(0xD0000000);   /* normal reporting mode */
    cst_write(0xD0000C00);
    cst_write(0xD0000100);
    return true;
}

/* Contacts of one report, in portrait panel coordinates */
#define TP_MAX 2
typedef struct {
    int n;
    struct { int px, py; } pt[TP_MAX];
} tp_frame_t;

static esp_err_t axs_read(tp_frame_t *f)
{
    enum { LEN = 2 + 6 * TP_MAX };
    static const uint8_t cmd[11] = { 0xb5, 0xab, 0xa5, 0x5a, 0, 0, 0, LEN, 0, 0, 0 };
    uint8_t b[LEN] = { 0 };
    f->n = 0;
    esp_err_t err = i2c_master_write_to_device(I2C_MASTER_NUM, AXS_ADDR, cmd, sizeof(cmd), I2C_TMO);
    if (err == ESP_OK) {
        err = i2c_master_read_from_device(I2C_MASTER_NUM, AXS_ADDR, b, sizeof(b), I2C_TMO);
    }
    if (err != ESP_OK) {
        return err;
    }
    ESP_LOGD("tpraw", "%02x %02x | %02x %02x %02x %02x %02x %02x | %02x %02x %02x %02x %02x %02x",
             b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13]);
    if (b[0] != 0 || b[1] > TP_MAX) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    /* a read that overlaps the controller's update restarts the report
     * part way through */
    for (int k = 2; k <= 5; k++) {
        if (b[1] > 0 && memcmp(b, b + k, 3) == 0) {
            return ESP_ERR_INVALID_RESPONSE;
        }
    }
    for (int i = 0; i < b[1]; i++) {
        const uint8_t *q = &b[2 + 6 * i];
        int along = ((q[0] & 0x0F) << 8) | q[1];
        int across = ((q[2] & 0x0F) << 8) | q[3];
        if (along > PANEL_H || across > PANEL_W || (along == 0 && across == 0)) {
            return ESP_ERR_INVALID_RESPONSE;
        }
        if ((q[0] >> 6) == 1) {
            continue;   /* lifting */
        }
        f->pt[f->n].px = across;
        f->pt[f->n].py = PANEL_H - along;
        f->n++;
    }
    return ESP_OK;
}

static esp_err_t cst_read(tp_frame_t *f)
{
    static const uint8_t reg[4] = { 0xD0, 0x07, 0x00, 0x00 };
    uint8_t b[4 + 5 * 5] = { 0 };
    esp_err_t err = i2c_master_write_to_device(I2C_MASTER_NUM, CST_ADDR, reg, 4, I2C_TMO);
    if (err == ESP_OK) {
        err = i2c_master_read_from_device(I2C_MASTER_NUM, CST_ADDR, b, 9, I2C_TMO);
    }
    if (err != ESP_OK) {
        return err;
    }
    int n = (b[3] & 0x0F) + (b[3] >> 4);
    if (n > 5) {
        cst_write(0xD00002AB);
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (n > 1) {
        err = i2c_master_read_from_device(I2C_MASTER_NUM, CST_ADDR, &b[9], (n - 1) * 5, I2C_TMO);
    }
    cst_write(0xD00002AB);   /* report consumed */
    if (err != ESP_OK) {
        return err;
    }
    uint16_t sum = 0x55;
    for (int i = 0; i < n * 5; i++) {
        sum += b[4 + i];
    }
    if (sum != (uint16_t)(b[0] | b[1] << 8)) {
        return ESP_ERR_INVALID_CRC;
    }
    f->n = 0;
    if (b[2] == 0xFF && (b[3] & 0x0F) > 0) {
        const uint8_t *p = &b[4 + (b[3] >> 4) * 5];   /* keys come first */
        f->pt[0].px = p[0] | (p[3] & 0x0F) << 8;
        f->pt[0].py = p[1] | (p[3] & 0xF0) << 4;
        f->n = (p[4] >> 4) != 0;
    }
    return ESP_OK;
}

/* One finger drives the UI: the first to land. Contacts that show up while
 * it is down (finger pad on the narrow glass, ghosts of the sensor) stay
 * ignored until they lift, even after the first finger is gone. */
#define TP_MOVE_SLOP 90      /* same finger between two reports */
#define TP_LOST_MS   150     /* no reports: everything lifted */

typedef struct {
    bool live, ignored;
    int  x, y, seen;         /* seen: consecutive reports */
} tp_contact_t;

static portMUX_TYPE s_tp_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_tp_down, s_tp_latched;     /* latched: LVGL has not seen it yet */
static int  s_tp_x, s_tp_y;

static void touch_track(const tp_frame_t *f)
{
    static tp_contact_t c[TP_MAX];
    int ux[TP_MAX], uy[TP_MAX];
    bool used[TP_MAX] = { false }, matched[TP_MAX] = { false };
    for (int i = 0; i < f->n; i++) {
#if CONFIG_CANFLIGHT_TDLONG_FLIP
        ux[i] = LV_CLAMP(0, PANEL_H - 1 - f->pt[i].py, UI_W - 1);
        uy[i] = LV_CLAMP(0, f->pt[i].px, UI_H - 1);
#else
        ux[i] = LV_CLAMP(0, f->pt[i].py, UI_W - 1);
        uy[i] = LV_CLAMP(0, PANEL_W - 1 - f->pt[i].px, UI_H - 1);
#endif
    }
    /* the controller swaps its slots around: match by distance, nearest first */
    for (;;) {
        int bc = -1, bi = -1, bd = TP_MOVE_SLOP;
        for (int k = 0; k < TP_MAX; k++) {
            for (int i = 0; i < f->n; i++) {
                if (c[k].live && !matched[k] && !used[i]) {
                    int d = LV_MAX(abs(ux[i] - c[k].x), abs(uy[i] - c[k].y));
                    if (d < bd) {
                        bd = d;
                        bc = k;
                        bi = i;
                    }
                }
            }
        }
        if (bc < 0) {
            break;
        }
        matched[bc] = used[bi] = true;
        c[bc].x = ux[bi];
        c[bc].y = uy[bi];
        c[bc].seen++;
    }
    bool have_main = false;
    for (int k = 0; k < TP_MAX; k++) {
        if (!matched[k]) {
            c[k].live = false;
        }
        have_main |= c[k].live && !c[k].ignored;
    }
    for (int i = 0; i < f->n; i++) {
        for (int k = 0; k < TP_MAX && !used[i]; k++) {
            if (!c[k].live) {
                c[k] = (tp_contact_t){ .live = true, .ignored = have_main,
                                       .x = ux[i], .y = uy[i], .seen = 1 };
                have_main = true;
                used[i] = true;
            }
        }
    }
    bool down = false;
    int x = 0, y = 0;
    for (int k = 0; k < TP_MAX; k++) {
        /* a single stray report is no touch */
        if (c[k].live && !c[k].ignored && c[k].seen >= 2) {
            down = true;
            x = c[k].x;
            y = c[k].y;
        }
    }
    static bool was;
    if (down != was) {
        ESP_LOGD("tpraw", "%s %d,%d", down ? "PRESS" : "RELEASE", x, y);
        was = down;
    }
    portENTER_CRITICAL(&s_tp_mux);
    if (down) {
        s_tp_x = x;
        s_tp_y = y;
        s_tp_latched |= !s_tp_down;
    }
    s_tp_down = down;
    portEXIT_CRITICAL(&s_tp_mux);
}

/* Reads right after the interrupt: later reads collide with the
 * controller's next update and come out torn. */
static void touch_task(void *arg)
{
    tp_frame_t f = { 0 };
    for (;;) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(TP_LOST_MS)) == 0) {
            f.n = 0;
            touch_track(&f);
        } else if ((s_tp == TP_AXS ? axs_read(&f) : cst_read(&f)) == ESP_OK) {
            touch_track(&f);
        }
    }
}

static void touch_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    portENTER_CRITICAL(&s_tp_mux);
    data->point.x = s_tp_x;
    data->point.y = s_tp_y;
    data->state = s_tp_down || s_tp_latched ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
    s_tp_latched = false;
    portEXIT_CRITICAL(&s_tp_mux);
}

static void touch_init(void)
{
    /* AXS first: its reset came with the panel's, and GPIO2 must not be
     * driven on that revision without need */
    if (i2c_present(AXS_ADDR)) {
        s_tp = TP_AXS;
    } else if (cst_start()) {
        s_tp = TP_CST;
    }
    ESP_LOGI(TAG, "touch: %s", s_tp == TP_AXS ? "AXS15231B (0x3B)"
                             : s_tp == TP_CST ? "CST3530 (0x58)" : "NOT FOUND");
    if (s_tp == TP_NONE) {
        for (int a = 0x08; a < 0x78; a++) {
            if (i2c_present(a)) {
                ESP_LOGW(TAG, "i2c device at 0x%02x", a);
            }
        }
        return;
    }
    if (xTaskCreate(touch_task, "touch", 3072, NULL, LVGL_PORT_TASK_PRIORITY + 1,
                    &s_tp_task) != pdPASS) {
        s_tp = TP_NONE;
        return;
    }
    const gpio_config_t irq = {
        .pin_bit_mask = BIT64(PIN_TP_INT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&irq);
    esp_err_t err = gpio_install_isr_service(0);
    if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {
        gpio_isr_handler_add(PIN_TP_INT, tp_isr, NULL);
    }
}

/* SY6970 charger, set up as LilyGO's factory firmware does: no blinking
 * status LED without a battery, no OTG boost. Its I2C watchdog would
 * restore the defaults after 40 s, so that goes off too. */
static void pmu_init(void)
{
    uint8_t reg = 0x07, v;
    if (i2c_master_write_read_device(I2C_MASTER_NUM, PMU_ADDR, &reg, 1, &v, 1, I2C_TMO) != ESP_OK) {
        ESP_LOGW(TAG, "SY6970 charger not responding");
        return;
    }
    uint8_t w7[2] = { 0x07, (uint8_t)((v & ~0x30) | 0x40) };
    i2c_master_write_to_device(I2C_MASTER_NUM, PMU_ADDR, w7, 2, I2C_TMO);
    reg = 0x03;
    if (i2c_master_write_read_device(I2C_MASTER_NUM, PMU_ADDR, &reg, 1, &v, 1, I2C_TMO) == ESP_OK) {
        uint8_t w3[2] = { 0x03, (uint8_t)(v & ~0x20) };
        i2c_master_write_to_device(I2C_MASTER_NUM, PMU_ADDR, w3, 2, I2C_TMO);
    }
}

/* ---------- LVGL ---------- */

static SemaphoreHandle_t s_lvgl_mux;

static void flush_cb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *px)
{
    if (lv_disp_flush_is_last(drv)) {
        esp_err_t err = panel_push();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "frame push: %s", esp_err_to_name(err));
        }
    }
    lv_disp_flush_ready(drv);
}

static void tick_cb(void *arg)
{
    lv_tick_inc(LVGL_PORT_TICK_PERIOD_MS);
}

static void lvgl_task(void *arg)
{
    while (1) {
        uint32_t wait = LVGL_PORT_TASK_MAX_DELAY_MS;
        if (lvgl_port_lock(-1)) {
            wait = lv_timer_handler();
            lvgl_port_unlock();
        }
        wait = LV_CLAMP(LVGL_PORT_TASK_MIN_DELAY_MS, wait, LVGL_PORT_TASK_MAX_DELAY_MS);
        vTaskDelay(pdMS_TO_TICKS(wait));
    }
}

bool lvgl_port_lock(int timeout_ms)
{
    assert(s_lvgl_mux != NULL);
    return xSemaphoreTakeRecursive(s_lvgl_mux, timeout_ms < 0 ? portMAX_DELAY
                                                              : pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

void lvgl_port_unlock(void)
{
    xSemaphoreGiveRecursive(s_lvgl_mux);
}

esp_err_t waveshare_esp32_s3_rgb_lcd_init(void)
{
    /* dark until main.c says the first real frame is up */
    const ledc_timer_config_t lt = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&lt), TAG, "ledc timer");
    const ledc_channel_config_t lc = {
        .gpio_num = PIN_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&lc), TAG, "ledc channel");

    s_fb = heap_caps_aligned_calloc(64, UI_W * UI_H, 2, MALLOC_CAP_SPIRAM);
    s_band[0] = heap_caps_malloc(BAND_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_band[1] = heap_caps_malloc(BAND_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (s_fb == NULL || s_band[0] == NULL || s_band[1] == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ESP_RETURN_ON_ERROR(panel_init(), TAG, "panel");
    int64_t t0 = esp_timer_get_time();
    ESP_RETURN_ON_ERROR(panel_push(), TAG, "first frame");
    ESP_LOGI(TAG, "full frame push: %d us", (int)(esp_timer_get_time() - t0));

    const i2c_config_t ic = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PIN_SDA,
        .scl_io_num = PIN_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 200000,   /* LilyGO's rate for the CST3530 */
    };
    ESP_RETURN_ON_ERROR(i2c_param_config(I2C_MASTER_NUM, &ic), TAG, "i2c");
    ESP_RETURN_ON_ERROR(i2c_driver_install(I2C_MASTER_NUM, ic.mode, 0, 0, 0), TAG, "i2c");
    pmu_init();
    touch_init();

    lv_init();
    const esp_timer_create_args_t ta = { .callback = tick_cb, .name = "lv_tick" };
    esp_timer_handle_t th;
    ESP_RETURN_ON_ERROR(esp_timer_create(&ta, &th), TAG, "tick");
    ESP_RETURN_ON_ERROR(esp_timer_start_periodic(th, LVGL_PORT_TICK_PERIOD_MS * 1000), TAG, "tick");

    static lv_disp_draw_buf_t db;
    static lv_disp_drv_t dd;
    lv_disp_draw_buf_init(&db, s_fb, NULL, UI_W * UI_H);
    lv_disp_drv_init(&dd);
    dd.hor_res = UI_W;
    dd.ver_res = UI_H;
    dd.flush_cb = flush_cb;
    dd.draw_buf = &db;
    dd.direct_mode = 1;
    lv_disp_drv_register(&dd);

    if (s_tp != TP_NONE) {
        static lv_indev_drv_t id;
        lv_indev_drv_init(&id);
        id.type = LV_INDEV_TYPE_POINTER;
        id.read_cb = touch_read_cb;
        lv_indev_drv_register(&id);
    }

    s_lvgl_mux = xSemaphoreCreateRecursiveMutex();
    if (s_lvgl_mux == NULL) {
        return ESP_ERR_NO_MEM;
    }
    BaseType_t core = LVGL_PORT_TASK_CORE < 0 ? tskNO_AFFINITY : LVGL_PORT_TASK_CORE;
    if (xTaskCreatePinnedToCore(lvgl_task, "lvgl", LVGL_PORT_TASK_STACK_SIZE, NULL,
                                LVGL_PORT_TASK_PRIORITY, NULL, core) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* ---------- board API shared with the RGB boards ---------- */

const char *waveshare_lcd_board_name(void)
{
    return "LilyGO T-Display-S3-Long";
}

void *waveshare_lcd_get_fb(void)
{
    return s_fb;
}

void waveshare_lcd_get_res(int *w, int *h)
{
    *w = UI_W;
    *h = UI_H;
}

bool waveshare_rgb_lcd_bl_dimmable(void)
{
    return true;
}

static esp_err_t bl_duty(uint32_t duty)
{
    ESP_RETURN_ON_ERROR(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty), TAG, "duty");
    return ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

esp_err_t waveshare_rgb_lcd_bl_pct(int pct)
{
    pct = LV_CLAMP(5, pct, 100);
    return bl_duty((uint32_t)pct * 1024 / 100);   /* 1024 of 10 bits = fully on */
}

esp_err_t waveshare_rgb_lcd_bl_on(void)
{
    return bl_duty(1024);
}

esp_err_t waveshare_rgb_lcd_bl_off(void)
{
    return bl_duty(0);
}

#endif /* CONFIG_CANFLIGHT_BOARD_TDISPLAY_LONG */
