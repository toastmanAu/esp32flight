/* Sunton ESP32-2424S012: GC9A01 on SPI, CST816D touch on I2C */
#include "app.h"

#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lvgl.h"

static const char *TAG = "board";

#define PIN_SCK   6
#define PIN_MOSI  7
#define PIN_DC    2
#define PIN_CS    10
#define PIN_BL    3
#define PIN_SDA   4
#define PIN_SCL   5
#define PIN_TPRST 1
#define PIN_BOOT  9
#define LCD       240
#define BUF_ROWS  24

static esp_lcd_panel_io_handle_t s_io;
static i2c_master_dev_handle_t s_tp;
static SemaphoreHandle_t s_mux;
static lv_disp_drv_t s_dd;

/* GC9A01 power-on table: length, command, data */
static const uint8_t k_init[] = {
    0, 0xFE, 0, 0xEF, 1, 0xEB, 0x14, 1, 0x84, 0x40, 1, 0x85, 0xFF, 1, 0x86, 0xFF,
    1, 0x87, 0xFF, 1, 0x88, 0x0A, 1, 0x89, 0x21, 1, 0x8A, 0x00, 1, 0x8B, 0x80,
    1, 0x8C, 0x01, 1, 0x8D, 0x01, 1, 0x8E, 0xFF, 1, 0x8F, 0xFF,
    2, 0xB6, 0x00, 0x20, 1, 0x36, 0x08, 1, 0x3A, 0x05,
    4, 0x90, 0x08, 0x08, 0x08, 0x08, 1, 0xBD, 0x06, 1, 0xBC, 0x00,
    3, 0xFF, 0x60, 0x01, 0x04, 1, 0xC3, 0x13, 1, 0xC4, 0x13, 1, 0xC9, 0x22,
    1, 0xBE, 0x11, 2, 0xE1, 0x10, 0x0E, 3, 0xDF, 0x21, 0x0C, 0x02,
    6, 0xF0, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A, 6, 0xF1, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F,
    6, 0xF2, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A, 6, 0xF3, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F,
    2, 0xED, 0x1B, 0x0B, 1, 0xAE, 0x77, 1, 0xCD, 0x63,
    9, 0x70, 0x07, 0x07, 0x04, 0x0E, 0x0F, 0x09, 0x07, 0x08, 0x03, 1, 0xE8, 0x34,
    12, 0x62, 0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70,
    12, 0x63, 0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13, 0x71, 0xF3, 0x70, 0x70,
    7, 0x64, 0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07,
    10, 0x66, 0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00, 0x00, 0x00,
    10, 0x67, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98,
    7, 0x74, 0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00, 2, 0x98, 0x3E, 0x07,
    0, 0x35, 0, 0x21,
};

static bool flushed(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *e, void *ctx)
{
    lv_disp_flush_ready(&s_dd);
    return false;
}

static void flush_cb(lv_disp_drv_t *d, const lv_area_t *a, lv_color_t *px)
{
    const uint8_t x[4] = { 0, a->x1, 0, a->x2 }, y[4] = { 0, a->y1, 0, a->y2 };
    esp_lcd_panel_io_tx_param(s_io, 0x2A, x, 4);
    esp_lcd_panel_io_tx_param(s_io, 0x2B, y, 4);
    esp_lcd_panel_io_tx_color(s_io, 0x2C, px, lv_area_get_size(a) * 2);
}

static void touch_cb(lv_indev_drv_t *d, lv_indev_data_t *data)
{
    static lv_point_t last;
    /* the chip sleeps, and does not answer, until it is touched */
    uint8_t reg = 0x02, b[5];
    data->state = LV_INDEV_STATE_RELEASED;
    if (i2c_master_transmit_receive(s_tp, &reg, 1, b, sizeof(b), 20) == ESP_OK &&
        (b[0] & 0x0F) == 1 && (b[1] >> 6) != 1) {
        int x = (b[1] & 0x0F) << 8 | b[2], y = (b[3] & 0x0F) << 8 | b[4];
        if (x < LCD && y < LCD) {
            last.x = x;
            last.y = y;
            data->state = LV_INDEV_STATE_PRESSED;
        }
    }
    data->point = last;
}

static void tick_cb(void *arg)
{
    lv_tick_inc(5);
}

static void lvgl_task(void *arg)
{
    for (;;) {
        uint32_t ms = 20;
        if (board_lock(-1)) {
            ms = lv_timer_handler();
            board_unlock();
        }
        vTaskDelay(pdMS_TO_TICKS(LV_CLAMP(5, ms, 30)));
    }
}

bool board_lock(int ms)
{
    return xSemaphoreTakeRecursive(s_mux, ms < 0 ? portMAX_DELAY : pdMS_TO_TICKS(ms)) == pdTRUE;
}

void board_unlock(void)
{
    xSemaphoreGiveRecursive(s_mux);
}

bool board_button(void)
{
    return gpio_get_level(PIN_BOOT) == 0;
}

void board_init(void)
{
    const spi_bus_config_t bus = {
        .sclk_io_num = PIN_SCK, .mosi_io_num = PIN_MOSI, .miso_io_num = -1,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
        .max_transfer_sz = LCD * BUF_ROWS * 2 + 16,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    const esp_lcd_panel_io_spi_config_t ioc = {
        .cs_gpio_num = PIN_CS, .dc_gpio_num = PIN_DC, .pclk_hz = 80 * 1000 * 1000,
        .trans_queue_depth = 4, .lcd_cmd_bits = 8, .lcd_param_bits = 8,
        .on_color_trans_done = flushed,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &ioc, &s_io));
    esp_lcd_panel_io_tx_param(s_io, 0x01, NULL, 0);   /* no reset pin */
    vTaskDelay(pdMS_TO_TICKS(150));
    for (size_t i = 0; i < sizeof(k_init); i += 2 + k_init[i]) {
        esp_lcd_panel_io_tx_param(s_io, k_init[i + 1], k_init[i] ? &k_init[i + 2] : NULL, k_init[i]);
    }
    esp_lcd_panel_io_tx_param(s_io, 0x11, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(120));

    const gpio_config_t boot = {
        .pin_bit_mask = BIT64(PIN_BOOT), .mode = GPIO_MODE_INPUT, .pull_up_en = 1,
    };
    gpio_config(&boot);
    const gpio_config_t rst = { .pin_bit_mask = BIT64(PIN_TPRST), .mode = GPIO_MODE_OUTPUT };
    gpio_config(&rst);
    gpio_set_level(PIN_TPRST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_TPRST, 1);
    vTaskDelay(pdMS_TO_TICKS(60));

    const i2c_master_bus_config_t ib = {
        .i2c_port = 0, .sda_io_num = PIN_SDA, .scl_io_num = PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t i2c;
    ESP_ERROR_CHECK(i2c_new_master_bus(&ib, &i2c));
    bool tp = i2c_master_probe(i2c, 0x15, 50) == ESP_OK;
    ESP_LOGI(TAG, "touch CST816D: %s", tp ? "found" : "NOT FOUND");
    if (tp) {
        const i2c_device_config_t dc = { .device_address = 0x15, .scl_speed_hz = 400000 };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c, &dc, &s_tp));
        const uint8_t awake[2] = { 0xFE, 0x01 };   /* no auto sleep */
        i2c_master_transmit(s_tp, awake, 2, 50);
        esp_log_level_set("i2c.master", ESP_LOG_NONE);
    }

    lv_init();
    s_mux = xSemaphoreCreateRecursiveMutex();
    static lv_disp_draw_buf_t db;
    lv_color_t *b1 = heap_caps_malloc(LCD * BUF_ROWS * 2, MALLOC_CAP_DMA);
    lv_color_t *b2 = heap_caps_malloc(LCD * BUF_ROWS * 2, MALLOC_CAP_DMA);
    assert(b1 && b2);
    lv_disp_draw_buf_init(&db, b1, b2, LCD * BUF_ROWS);
    lv_disp_drv_init(&s_dd);
    s_dd.hor_res = s_dd.ver_res = LCD;
    s_dd.flush_cb = flush_cb;
    s_dd.draw_buf = &db;
    lv_disp_drv_register(&s_dd);
    if (tp) {
        static lv_indev_drv_t id;
        lv_indev_drv_init(&id);
        id.type = LV_INDEV_TYPE_POINTER;
        id.read_cb = touch_cb;
        id.long_press_time = 700;
        lv_indev_drv_register(&id);
    }
    const esp_timer_create_args_t ta = { .callback = tick_cb, .name = "lv" };
    esp_timer_handle_t th;
    ESP_ERROR_CHECK(esp_timer_create(&ta, &th));
    ESP_ERROR_CHECK(esp_timer_start_periodic(th, 5000));

    /* paint once before the light goes on */
    ui_init();
    lv_refr_now(NULL);
    vTaskDelay(pdMS_TO_TICKS(30));
    esp_lcd_panel_io_tx_param(s_io, 0x29, NULL, 0);
    const ledc_timer_config_t lt = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 5000, .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&lt);
    const ledc_channel_config_t lc = {
        .gpio_num = PIN_BL, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0, .duty = 900,
    };
    ledc_channel_config(&lc);
    xTaskCreate(lvgl_task, "lvgl", 6144, NULL, 3, NULL);
}
