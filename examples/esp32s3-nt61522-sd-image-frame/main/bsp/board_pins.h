#pragma once

/* ==========================================================================
 * 7.09" six-color EPD (NT61522 x2) adapter -> ESP32-S3 GPIO mapping
 *
 * Adapter J2 is a 1x12 2.54 mm header. BS0/BS1 are tied low (4-wire SPI:
 * DC used, data on SI0 only). There is no GPIO-controlled EPD rail switch.
 *
 * EPD adapter J2  <->  ESP32-S3 GPIO   (same as esp32s3-pv61522-spi-bringup)
 * ---------------------------------------------------------------------------
 *  J2-1   GND     -> GND
 *  J2-2   RST_N   -> GPIO47
 *  J2-3   BUSY_N  -> GPIO38
 *  J2-4   DC_X    -> GPIO39
 *  J2-5   CSB_M   -> GPIO40
 *  J2-6   CSB_S   -> GPIO41
 *  J2-7   SCL     -> GPIO42
 *  J2-8   SI0     -> GPIO16
 *  J2-9   SI1     -> GPIO15 (unused in 4-wire SPI)
 *  J2-10  SI2     -> GPIO14 (unused)
 *  J2-11  SI3     -> GPIO13 (unused)
 *  J2-12  +3V3    -> +3V3
 * ---------------------------------------------------------------------------
 *  With octal PSRAM (R8)
 *  GPIO35-37 are reserved; with 16 MB octal flash (e.g. N16R8) GPIO26-32 too.
 *  Adjust these macros to match your own wiring before building.
 * ========================================================================== */

/* --- EPD 4-line SPI + control --- */
#define PIN_EPD_RST   47   /* J2-2  RST_N  */
#define PIN_EPD_BUSY  38   /* J2-3  BUSY_N */
#define PIN_EPD_DC    39   /* J2-4  DC_X   */
#define PIN_EPD_CS0   40   /* J2-5  CSB_M  (master / IC0) */
#define PIN_EPD_CS1   41   /* J2-6  CSB_S  (slave  / IC1) */
#define PIN_EPD_SCK   42   /* J2-7  SCL    */
#define PIN_EPD_D0    16   /* J2-8  SI0 / MOSI */
#define PIN_EPD_D1    15   /* J2-9  SI1    */
#define PIN_EPD_D2    14   /* J2-10 SI2    */
#define PIN_EPD_D3    13   /* J2-11 SI3    */

/* --- TF/SD card (SDMMC, 4-bit, GPIO matrix), TF-123-ARP9H17 ---
 * Per schematic: D2=GPIO1 D3=GPIO2 CMD=GPIO4 CLK=GPIO6 D0=GPIO7 D1=GPIO8.
 * SD_DETECT is on GPIO5 but is never read; SD presence is probed in software
 * by initializing the card. */
#define PIN_SD_CLK    6
#define PIN_SD_CMD    4
#define PIN_SD_D0     7
#define PIN_SD_D1     8
#define PIN_SD_D2     1
#define PIN_SD_D3     2

/* No GPIO-controlled EPD rail switch on this adapter. */
#define PIN_EPD_PWR   (-1)

/* --- BOOT button: hold >= 3 s to trigger a full-white EPD refresh ---
 * The BOOT key is on GPIO0, active low (internal pull-up). */
#define PIN_BOOT_BTN  0

/* --- EC11 rotary encoder push button (GPIO45, active low) ---
 * Hold >= 1.5 s to display the next image found on the SD card.
 * GPIO45 is a strapping pin (VDD_SPI); it is only read after boot. */
#define PIN_EC11_PUSH 45

/* --- SD card FAT volume mount point --- */
#define SD_MOUNT_POINT "/sdcard"
