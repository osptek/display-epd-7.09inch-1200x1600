#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"

#include "board_pins.h"
#include "epd709.h"

#define EPD_SPI_HOST        SPI2_HOST
#define EPD_SPI_FREQ_HZ     (5 * 1000 * 1000)
/* P4 GPSPI DMA single-transaction max = SPI_MS_DATA_BITLEN = 0x3FFFF bit
   (= 32767 bytes). Keep the chunk well under that limit. */
#define EPD_SPI_CHUNK_SIZE  16384
#define EPD_INIT_BUSY_TIMEOUT_MS     15000
#define EPD_REFRESH_BUSY_TIMEOUT_MS  60000

/* single driver IC framebuffer: 1200x1600 / 2 pixels, 4 bits per pixel */
#define EPD_IMAGE_BYTES_PER_IC  480000
#define EPD_COLOR_BAR_BYTES     80000

#define CMD_PSR   0x00
#define CMD_PWR   0x01
#define CMD_POF   0x02
#define CMD_POFS  0x03
#define CMD_PON   0x04
#define CMD_BTST_N 0x05
#define CMD_BTST_P 0x06
#define CMD_DTM   0x10
#define CMD_DRF   0x12
#define CMD_PLL   0x30
#define CMD_CDI   0x50
#define CMD_TCON  0x60
#define CMD_TRES  0x61
#define CMD_AN_TM 0x74
#define CMD_PTLW  0x83
#define CMD_AGID  0x86
#define CMD_CMDA4 0xA4
#define CMD_DCDC  0xA5
#define CMD_BUCK_BOOST_VDDN 0xB0
#define CMD_TFT_VCOM_POWER 0xB1
#define CMD_EN_BUF 0xB6
#define CMD_BOOST_VDDP_EN 0xB7
#define CMD_CCSET 0xE0
#define CMD_PWS   0xE3
#define CMD_CMD66 0xF0

static const char *TAG = "epd709";

static spi_device_handle_t s_spi;
static uint8_t *s_chunk;
static size_t s_chunk_size;
static bool s_spi_inited;

static const uint8_t s_cs_pin[2] = { PIN_EPD_CS0, PIN_EPD_CS1 };

static const uint8_t PSR_V[2] = { 0xDF, 0x6B };
static const uint8_t PWR_V[6] = { 0x0F, 0x00, 0x28, 0x2C, 0x28, 0x38 };
static const uint8_t POF_V[1] = { 0x01 };
static const uint8_t POFS_MV[4] = { 0x00, 0xC0, 0x03, 0xA8 };
static const uint8_t POFS_SV[4] = { 0x00, 0xC0, 0x03, 0x9A };
static const uint8_t DRF_V[1] = { 0x00 };
static const uint8_t PLL_V[1] = { 0x08 };
static const uint8_t CDI_V[1] = { 0x37 };
static const uint8_t TCON_V[2] = { 0x03, 0x03 };
static const uint8_t TRES_V[4] = { 0x04, 0xB0, 0x03, 0x20 };
static const uint8_t CMD66_V[6] = { 0x49, 0x55, 0x13, 0x5D, 0x05, 0x10 };
static const uint8_t EN_BUF_V[1] = { 0x07 };
static const uint8_t CCSET_V[1] = { 0x01 };
static const uint8_t PWS_V[1] = { 0x22 };
static const uint8_t AN_TM_V[9] = { 0x00, 0x0C, 0x0C, 0xD9, 0xDD, 0xDD, 0x15, 0x15, 0x55 };
static const uint8_t AGID_V[1] = { 0x10 };
static const uint8_t CMDA4_V[9] = { 0x03, 0x00, 0x01, 0x03, 0x00, 0x03, 0x00, 0x00, 0x00 };
static const uint8_t DCDC_V[3] = { 0x44, 0x54, 0x00 };
static const uint8_t BTST_P_V[2] = { 0xE0, 0x20 };
static const uint8_t BOOST_VDDP_EN_V[1] = { 0x01 };
static const uint8_t BTST_N_V[2] = { 0xE0, 0x20 };
static const uint8_t BUCK_BOOST_VDDN_V[1] = { 0x01 };
static const uint8_t TFT_VCOM_POWER_V[1] = { 0x02 };

static bool s_pwr_cfg;
static bool s_pwr_enabled = true;
static int64_t s_pwr_off_us;

static void delay_ms(unsigned int ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static esp_err_t epd_power_cfg(void)
{
#if PIN_EPD_PWR >= 0
    if (s_pwr_cfg) {
        return ESP_OK;
    }
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_EPD_PWR),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    if (err == ESP_OK) {
        s_pwr_cfg = true;
    }
    return err;
#else
    /* No GPIO-controlled rail: the adapter J2-1 is fed from +3V3. */
    s_pwr_cfg = true;
    return ESP_OK;
#endif
}

void epd_power_on(void)
{
    if (PIN_EPD_PWR < 0) {
        s_pwr_enabled = true;
        return;
    }
    if (epd_power_cfg() != ESP_OK) {
        return;
    }
    gpio_set_level((gpio_num_t)PIN_EPD_PWR, 0);
    s_pwr_enabled = false;
    s_pwr_off_us = esp_timer_get_time();
    delay_ms(100);
    gpio_set_level((gpio_num_t)PIN_EPD_PWR, 1);
    s_pwr_enabled = true;
    s_pwr_off_us = 0;
    delay_ms(200);
}

void epd_power_off(void)
{
    if (PIN_EPD_PWR < 0) {
        s_pwr_enabled = true;
        return;
    }
    if (epd_power_cfg() != ESP_OK) {
        return;
    }
    gpio_set_level((gpio_num_t)PIN_EPD_PWR, 0);
    s_pwr_enabled = false;
    s_pwr_off_us = esp_timer_get_time();
    delay_ms(200);
}

esp_err_t epd_power_set(bool enable)
{
    if (PIN_EPD_PWR < 0) {
        return enable ? ESP_OK : ESP_ERR_NOT_SUPPORTED;
    }
    esp_err_t err = epd_power_cfg();
    if (err != ESP_OK) {
        return err;
    }

    if (enable) {
        if (!s_pwr_enabled) {
            if (s_pwr_off_us != 0) {
                int64_t elapsed_ms = (esp_timer_get_time() - s_pwr_off_us) / 1000;
                if (elapsed_ms < EPD_POWER_MIN_OFF_MS) {
                    return ESP_ERR_INVALID_STATE;
                }
            }
            s_pwr_enabled = true;
            s_pwr_off_us = 0;
        }
        gpio_set_level((gpio_num_t)PIN_EPD_PWR, 1);
    } else {
        gpio_set_level((gpio_num_t)PIN_EPD_PWR, 0);
        s_pwr_enabled = false;
        s_pwr_off_us = esp_timer_get_time();
    }
    return ESP_OK;
}

bool epd_power_enabled(void)
{
    if (PIN_EPD_PWR < 0) {
        return true;
    }
    return s_pwr_enabled;
}

int epd_power_off_ms_remaining(void)
{
    if (PIN_EPD_PWR < 0) {
        return 0;
    }
    if (s_pwr_enabled || s_pwr_off_us == 0) {
        return 0;
    }
    int64_t elapsed_ms = (esp_timer_get_time() - s_pwr_off_us) / 1000;
    if (elapsed_ms >= EPD_POWER_MIN_OFF_MS) {
        return 0;
    }
    return (int)(EPD_POWER_MIN_OFF_MS - elapsed_ms);
}

static void gpio_float(uint64_t mask)
{
    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
}

static void gpio_init_default(void)
{
    gpio_config_t dc = {
        .pin_bit_mask = (1ULL << PIN_EPD_DC),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&dc);
    gpio_set_level((gpio_num_t)PIN_EPD_DC, 0);

    gpio_config_t ctrl = {
        .pin_bit_mask = (1ULL << PIN_EPD_RST) | (1ULL << PIN_EPD_CS0) | (1ULL << PIN_EPD_CS1),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&ctrl);
    gpio_set_level((gpio_num_t)PIN_EPD_CS0, 1);
    gpio_set_level((gpio_num_t)PIN_EPD_CS1, 1);
    gpio_set_level((gpio_num_t)PIN_EPD_RST, 1);

    /* Only release the SPI pins before the bus is configured; afterwards the
       SPI driver owns them and re-floating them would kill the output. */
    if (!s_spi_inited) {
        gpio_float((1ULL << PIN_EPD_SCK) | (1ULL << PIN_EPD_D0) |
                   (1ULL << PIN_EPD_D1) | (1ULL << PIN_EPD_D2) | (1ULL << PIN_EPD_D3));
    }

    gpio_config_t busy = {
        .pin_bit_mask = (1ULL << PIN_EPD_BUSY),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&busy);
}

static void set_cs(uint8_t index, int level)
{
    gpio_set_level((gpio_num_t)s_cs_pin[index], level);
}

static void set_cs_all(int level)
{
    set_cs(0, level);
    set_cs(1, level);
}

static int busy_level(void)
{
    return gpio_get_level((gpio_num_t)PIN_EPD_BUSY);
}

static bool wait_busy_high(const char *stage, uint32_t timeout_ms)
{
    int64_t start = esp_timer_get_time();
    while (!busy_level()) {
        if ((esp_timer_get_time() - start) / 1000 >= (int64_t)timeout_ms) {
            ESP_LOGE(TAG, "%s: BUSY timeout (%d)", stage, busy_level());
            return false;
        }
        delay_ms(10);
    }
    return true;
}

static bool wait_busy_low(uint32_t timeout_ms)
{
    int64_t start = esp_timer_get_time();
    while (busy_level()) {
        if ((esp_timer_get_time() - start) / 1000 >= (int64_t)timeout_ms) {
            return false;
        }
        delay_ms(5);
    }
    return true;
}

static bool spi_dev_init(void)
{
    if (s_spi_inited) {
        return true;
    }
    if (s_chunk == NULL) {
        /* Internal DMA RAM can be tight; fall back to smaller transfer chunks. */
        static const size_t wants[] = { EPD_SPI_CHUNK_SIZE, 8192, 4096, 2048 };
        for (size_t i = 0; i < sizeof(wants) / sizeof(wants[0]); i++) {
            s_chunk = heap_caps_aligned_alloc(32, wants[i], MALLOC_CAP_DMA);
            if (s_chunk != NULL) {
                s_chunk_size = wants[i];
                break;
            }
        }
        if (s_chunk == NULL) {
            ESP_LOGE(TAG, "chunk alloc failed");
            return false;
        }
    }

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_EPD_D0,
        .miso_io_num = PIN_EPD_D1,
        .sclk_io_num = PIN_EPD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .max_transfer_sz = (int)s_chunk_size,
        .flags = SPICOMMON_BUSFLAG_MASTER,
    };
    esp_err_t err = spi_bus_initialize(EPD_SPI_HOST, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(err));
        return false;
    }

    spi_device_interface_config_t dev = {
        .command_bits = 8,
        .clock_speed_hz = EPD_SPI_FREQ_HZ,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
        .cs_ena_posttrans = 3,
        .flags = SPI_DEVICE_HALFDUPLEX,
    };
    err = spi_bus_add_device(EPD_SPI_HOST, &dev, &s_spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device: %s", esp_err_to_name(err));
        return false;
    }
    s_spi_inited = true;
    return true;
}

static bool spi_tx(const uint8_t *data, unsigned int length)
{
    if (length == 0) {
        return true;
    }
    gpio_set_level((gpio_num_t)PIN_EPD_DC, 1);
    spi_transaction_ext_t trans = {
        .base = {
            .length = length * 8,
            .tx_buffer = data,
            .flags = SPI_TRANS_VARIABLE_CMD,
        },
        .command_bits = 0,
    };
    return spi_device_polling_transmit(s_spi, &trans.base) == ESP_OK;
}

static bool spi_cmd(uint8_t cmd)
{
    gpio_set_level((gpio_num_t)PIN_EPD_DC, 0);
    spi_transaction_t trans = {
        .cmd = cmd,
        .length = 0,
    };
    return spi_device_polling_transmit(s_spi, &trans) == ESP_OK;
}

static bool spi_transmit(uint8_t cmd, const uint8_t *data, unsigned int length)
{
    if (!spi_cmd(cmd)) {
        return false;
    }
    if (data == NULL || length == 0) {
        return true;
    }
    if (length <= s_chunk_size) {
        memcpy(s_chunk, data, length);
        return spi_tx(s_chunk, length);
    }
    return false;
}

static bool spi_transmit_data(const uint8_t *data, unsigned long length)
{
    while (length > 0) {
        unsigned int n = (length > s_chunk_size) ? (unsigned int)s_chunk_size : (unsigned int)length;
        if (!spi_tx(data, n)) {
            return false;
        }
        data += n;
        length -= n;
    }
    return true;
}

static bool spi_receive(uint8_t cmd, uint8_t *data, unsigned int length)
{
    if (!spi_cmd(cmd)) {
        return false;
    }
    if (length == 0) {
        return true;
    }
    gpio_set_level((gpio_num_t)PIN_EPD_DC, 1);
    spi_transaction_ext_t trans = {
        .base = {
            .rxlength = length * 8,
            .flags = SPI_TRANS_VARIABLE_CMD,
        },
        .command_bits = 0,
    };
    if (length <= 4) {
        trans.base.flags |= SPI_TRANS_USE_RXDATA;
    } else {
        trans.base.rx_buffer = data;
    }
    if (spi_device_polling_transmit(s_spi, &trans.base) != ESP_OK) {
        return false;
    }
    if (length <= 4) {
        memcpy(data, trans.base.rx_data, length);
    }
    return true;
}

static void write_epd(uint8_t cmd, const uint8_t *data, unsigned int length)
{
    spi_transmit(cmd, data, length);
}

static void epd_hardware_reset(void)
{
    delay_ms(5);
    gpio_set_level((gpio_num_t)PIN_EPD_RST, 0);
    delay_ms(20);
    gpio_set_level((gpio_num_t)PIN_EPD_RST, 1);
    delay_ms(50);
}

static bool init_sequence(void)
{
    set_cs(0, 0);
    write_epd(CMD_AN_TM, AN_TM_V, sizeof(AN_TM_V));
    set_cs_all(1);

    set_cs_all(0);
    write_epd(CMD_CMD66, CMD66_V, sizeof(CMD66_V));
    set_cs_all(1);

    set_cs_all(0);
    write_epd(CMD_PSR, PSR_V, sizeof(PSR_V));
    set_cs_all(1);

    set_cs(0, 0);
    write_epd(CMD_DCDC, DCDC_V, sizeof(DCDC_V));
    set_cs_all(1);
    delay_ms(100);

    set_cs_all(0);
    write_epd(CMD_PLL, PLL_V, sizeof(PLL_V));
    set_cs_all(1);

    set_cs_all(0);
    write_epd(CMD_CDI, CDI_V, sizeof(CDI_V));
    set_cs_all(1);

    set_cs_all(0);
    write_epd(CMD_TCON, TCON_V, sizeof(TCON_V));
    set_cs_all(1);

    set_cs(0, 0);
    write_epd(CMD_POFS, POFS_MV, sizeof(POFS_MV));
    set_cs_all(1);

    set_cs(1, 0);
    write_epd(CMD_POFS, POFS_SV, sizeof(POFS_SV));
    set_cs_all(1);

    set_cs_all(0);
    write_epd(CMD_AGID, AGID_V, sizeof(AGID_V));
    set_cs_all(1);

    set_cs_all(0);
    write_epd(CMD_PWS, PWS_V, sizeof(PWS_V));
    set_cs_all(1);

    set_cs_all(0);
    write_epd(CMD_CCSET, CCSET_V, sizeof(CCSET_V));
    set_cs_all(1);

    set_cs_all(0);
    write_epd(CMD_TRES, TRES_V, sizeof(TRES_V));
    set_cs_all(1);

    set_cs(0, 0);
    write_epd(CMD_CMDA4, CMDA4_V, sizeof(CMDA4_V));
    set_cs_all(1);

    set_cs(0, 0);
    write_epd(CMD_PWR, PWR_V, sizeof(PWR_V));
    set_cs_all(1);

    set_cs(0, 0);
    write_epd(CMD_EN_BUF, EN_BUF_V, sizeof(EN_BUF_V));
    set_cs_all(1);
    delay_ms(100);

    set_cs(0, 0);
    write_epd(CMD_BTST_P, BTST_P_V, sizeof(BTST_P_V));
    set_cs_all(1);
    delay_ms(100);

    set_cs(0, 0);
    write_epd(CMD_BOOST_VDDP_EN, BOOST_VDDP_EN_V, sizeof(BOOST_VDDP_EN_V));
    set_cs_all(1);
    delay_ms(100);

    set_cs(0, 0);
    write_epd(CMD_BTST_N, BTST_N_V, sizeof(BTST_N_V));
    set_cs_all(1);
    delay_ms(100);

    set_cs(0, 0);
    write_epd(CMD_BUCK_BOOST_VDDN, BUCK_BOOST_VDDN_V, sizeof(BUCK_BOOST_VDDN_V));
    set_cs_all(1);
    delay_ms(100);

    set_cs(0, 0);
    write_epd(CMD_TFT_VCOM_POWER, TFT_VCOM_POWER_V, sizeof(TFT_VCOM_POWER_V));
    set_cs_all(1);
    delay_ms(100);

    return true;
}

bool epd_init(void)
{
    epd_power_on();
    gpio_init_default();
    epd_hardware_reset();
    if (!wait_busy_high("reset", EPD_INIT_BUSY_TIMEOUT_MS)) {
        return false;
    }
    if (!spi_dev_init()) {
        return false;
    }
    if (!init_sequence()) {
        return false;
    }
    ESP_LOGI(TAG, "init done");
    return true;
}

bool epd_read_status(uint8_t out[2][3])
{
    for (uint8_t ic = 0; ic < 2; ic++) {
        memset(out[ic], 0, 3);
        set_cs(ic, 0);
        bool ok = spi_receive(0xF2, out[ic], 3);
        set_cs(ic, 1);
        if (!ok) {
            return false;
        }
    }
    return true;
}

static void fill_color(uint8_t color, unsigned long bytes)
{
    memset(s_chunk, color, s_chunk_size);
    while (bytes > 0) {
        unsigned int n = (bytes > s_chunk_size) ? (unsigned int)s_chunk_size : (unsigned int)bytes;
        spi_transmit_data(s_chunk, n);
        bytes -= n;
    }
}

static bool epd_display(void)
{
    bool ok = false;
    do {
        set_cs_all(0);
        spi_cmd(CMD_PON);
        delay_ms(1);
        if (!wait_busy_high("PON", EPD_REFRESH_BUSY_TIMEOUT_MS)) {
            break;
        }
        set_cs_all(1);

        set_cs_all(0);
        delay_ms(30);
        write_epd(CMD_DRF, DRF_V, sizeof(DRF_V));
        delay_ms(1);
        if (!wait_busy_low(3000)) {
            ESP_LOGE(TAG, "DRF did not start: BUSY never went low");
            break;
        }
        if (!wait_busy_high("DRF", EPD_REFRESH_BUSY_TIMEOUT_MS)) {
            break;
        }
        set_cs_all(1);

        set_cs_all(0);
        write_epd(CMD_POF, POF_V, sizeof(POF_V));
        delay_ms(1);
        if (!wait_busy_high("POF", EPD_REFRESH_BUSY_TIMEOUT_MS)) {
            break;
        }
        set_cs_all(1);
        ok = true;
    } while (0);

    /* Do not leave the panel biased: release the rail (no-op without switch). */
    set_cs_all(1);
    if (ok) {
        delay_ms(500);
    }
    epd_power_off();
    return ok;
}

bool epd_clear(uint8_t color)
{
    for (uint8_t ic = 0; ic < 2; ic++) {
        set_cs(ic, 0);
        spi_cmd(CMD_DTM);
        fill_color(color, EPD_IMAGE_BYTES_PER_IC);
        set_cs(ic, 1);
    }
    return epd_display();
}

bool epd_color_bar(void)
{
    static const uint8_t colors[] = { EPD_BLACK, EPD_BLUE, EPD_GREEN, EPD_RED, EPD_YELLOW, EPD_WHITE };
    for (uint8_t ic = 0; ic < 2; ic++) {
        set_cs(ic, 0);
        spi_cmd(CMD_DTM);
        for (unsigned int band = 0; band < sizeof(colors); band++) {
            fill_color(colors[band], EPD_COLOR_BAR_BYTES);
        }
        set_cs(ic, 1);
    }
    return epd_display();
}

bool epd_write_image_file(FILE *f)
{
    if (f == NULL || s_chunk == NULL) {
        return false;
    }
    for (uint8_t ic = 0; ic < 2; ic++) {
        set_cs(ic, 0);
        if (!spi_cmd(CMD_DTM)) {
            set_cs(ic, 1);
            return false;
        }
        unsigned long remaining = EPD_IMAGE_BYTES_PER_IC;
        while (remaining > 0) {
            unsigned int n = (remaining > s_chunk_size) ? (unsigned int)s_chunk_size : (unsigned int)remaining;
            if (fread(s_chunk, 1, n, f) != n) {
                ESP_LOGE(TAG, "short read at IC%u", ic);
                set_cs(ic, 1);
                return false;
            }
            if (!spi_tx(s_chunk, n)) {
                set_cs(ic, 1);
                return false;
            }
            remaining -= n;
        }
        set_cs(ic, 1);
    }
    return true;
}

bool epd_refresh(void)
{
    return epd_display();
}

bool epd_write_image_buffer(const uint8_t *data, size_t len)
{
    if (data == NULL || s_chunk == NULL) {
        return false;
    }
    if (len < (size_t)EPD_IMAGE_BYTES_PER_IC * 2) {
        ESP_LOGE(TAG, "image buffer too small: %u", (unsigned)len);
        return false;
    }

    const uint8_t *p = data;
    for (uint8_t ic = 0; ic < 2; ic++) {
        set_cs(ic, 0);
        if (!spi_cmd(CMD_DTM)) {
            set_cs(ic, 1);
            return false;
        }
        unsigned long remaining = EPD_IMAGE_BYTES_PER_IC;
        while (remaining > 0) {
            unsigned int n = (remaining > s_chunk_size) ? (unsigned int)s_chunk_size : (unsigned int)remaining;
            memcpy(s_chunk, p, n);
            p += n;
            if (!spi_tx(s_chunk, n)) {
                set_cs(ic, 1);
                return false;
            }
            remaining -= n;
        }
        set_cs(ic, 1);
    }
    return true;
}

bool epd_show_buffer(const uint8_t *data, size_t len)
{
    if (!epd_write_image_buffer(data, len)) {
        return false;
    }
    return epd_refresh();
}

/* The panel has no MISO readback path; presence is inferred from the BUSY
   pulse instead. */
bool epd_present(bool power_rail, int *low_ms)
{
    if (low_ms) {
        *low_ms = 0;
    }
    if (power_rail) {
        epd_power_on();
    } else {
        epd_power_off();
    }
    gpio_init_default();
    epd_hardware_reset();
    if (!spi_dev_init()) {
        epd_power_off();
        return false;
    }

    if (power_rail) {
        set_cs_all(0);
        spi_cmd(CMD_PON);
        set_cs_all(1);
    }

    int64_t start = esp_timer_get_time();
    int low_samples = 0;
    bool seen_low = false;
    bool seen_high_after_low = false;
    while ((esp_timer_get_time() - start) / 1000 < 2000) {
        int lvl = busy_level();
        if (!lvl) {
            seen_low = true;
            low_samples++;
        } else if (seen_low) {
            seen_high_after_low = true;
            break;
        }
        delay_ms(1);
    }

    if (power_rail) {
        set_cs_all(0);
        write_epd(CMD_POF, POF_V, sizeof(POF_V));
        set_cs_all(1);
        delay_ms(50);
    }
    epd_power_off();

    if (low_ms) {
        *low_ms = low_samples;
    }
    return seen_low && seen_high_after_low;
}

bool epd_color_test(void)
{
    /* 2x2 dither tiles (row-major) for each landscape band; nibble color codes. */
    enum { K = 0x0, W = 0x1, Y = 0x2, R = 0x3, B = 0x5, G = 0x6 };
    static const uint16_t edges[13] = { 0, 133, 267, 400, 533, 667, 800,
                                        933, 1067, 1200, 1333, 1467, 1600 };
    static const uint8_t bands[12][4] = {
        { W, W, W, W },  /* white */
        { G, G, G, G },  /* green */
        { G, G, G, W },  /* green 3:1 white */
        { G, W, G, W },  /* green/white 1:1 */
        { G, W, W, W },  /* green 1:3 white */
        { G, Y, G, Y },  /* green/yellow 1:1 */
        { G, Y, W, W },  /* green/yellow/white */
        { Y, Y, Y, Y },  /* yellow */
        { R, R, R, R },  /* red */
        { B, B, B, B },  /* blue */
        { K, K, K, K },  /* black */
        { G, K, G, K },  /* green/black 1:1 */
    };

    if (s_chunk == NULL) {
        return false;
    }

    for (uint8_t ic = 0; ic < 2; ic++) {
        set_cs(ic, 0);
        if (!spi_cmd(CMD_DTM)) {
            set_cs(ic, 1);
            return false;
        }
        for (unsigned int y = 0; y < 1600; y += 16) {
            unsigned int rows = (1600 - y > 16) ? 16 : (1600 - y);
            uint8_t *row = s_chunk;
            for (unsigned int r = 0; r < rows; r++) {
                unsigned int yy = y + r;
                unsigned int host_x = 1599 - yy;
                unsigned int band = 0;
                while (band < 11 && host_x >= edges[band + 1]) {
                    band++;
                }
                uint8_t byte = ((yy & 1) == 0)
                    ? (uint8_t)((bands[band][1] << 4) | bands[band][3])
                    : (uint8_t)((bands[band][0] << 4) | bands[band][2]);
                /* Left/right split: each IC owns 600 pixels = 300 bytes per row. */
                memset(row, byte, 300);
                row += 300;
            }
            if (!spi_tx(s_chunk, rows * 300)) {
                set_cs(ic, 1);
                return false;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        set_cs(ic, 1);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    return epd_display();
}

bool epd_show_file(const char *path)
{
    if (path == NULL) {
        return false;
    }
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        ESP_LOGE(TAG, "open %s failed", path);
        return false;
    }
    bool ok = epd_write_image_file(f);
    fclose(f);
    if (!ok) {
        return false;
    }
    return epd_refresh();
}
