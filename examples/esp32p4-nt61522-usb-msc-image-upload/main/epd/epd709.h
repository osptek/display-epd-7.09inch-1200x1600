#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "esp_err.h"

/*
 * 7.09" six-color EPD (NT61522 x2) driver for a 4-wire SPI host.
 *
 * The pin mapping lives in main/bsp/board_pins.h. This adapter has no
 * GPIO-controlled EPD rail switch (PIN_EPD_PWR == -1), so the power on/off
 * calls are no-ops and reset is performed through RST_N.
 */

#define EPD_BLACK   0x00
#define EPD_WHITE   0x11
#define EPD_YELLOW  0x22
#define EPD_RED     0x33
#define EPD_BLUE    0x55
#define EPD_GREEN   0x66

#define EPD_POWER_MIN_OFF_MS 1000

/* Enable the EPD 3V3 rail (no-op when PIN_EPD_PWR < 0). */
void epd_power_on(void);

/* Disable the EPD rail (no-op when PIN_EPD_PWR < 0). */
void epd_power_off(void);

/* Immediate rail control; returns ESP_ERR_NOT_SUPPORTED if no switch. */
esp_err_t epd_power_set(bool enable);
bool epd_power_enabled(void);
int epd_power_off_ms_remaining(void);

/* Full reset + init sequence; returns false on BUSY/SPI failure. */
bool epd_init(void);

/* Read 0xF2 status from both driver ICs (init must have run). */
bool epd_read_status(uint8_t out[2][3]);

/* Fill both ICs with one color and refresh. Caller must have run epd_init. */
bool epd_clear(uint8_t color);

/* Six horizontal color stripes (black blue green red yellow white) + refresh. */
bool epd_color_bar(void);

/* Landscape color test card (green mixes, primaries) generated on-device + refresh. */
bool epd_color_test(void);

/* Stream a prepared 4bpp framebuffer (IC0 480000 B then IC1 480000 B) into both ICs. */
bool epd_write_image_file(FILE *f);

/* Stream a prepared 960000-byte 4bpp framebuffer from memory (IC0 then IC1). */
bool epd_write_image_buffer(const uint8_t *data, size_t len);

/* Memory variant: stream the buffer, then PON/DRF/POF refresh. */
bool epd_show_buffer(const uint8_t *data, size_t len);

/* PON/DRF/POF for the data already loaded (call after epd_write_image_file). */
bool epd_refresh(void);

/* Convenience: open, stream both ICs, close, then refresh. */
bool epd_show_file(const char *path);

/* Quick presence probe (BUSY pulse on PON, no DRF). */
bool epd_present(bool power_rail, int *low_ms);
