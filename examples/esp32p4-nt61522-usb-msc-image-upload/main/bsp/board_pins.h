#pragma once

/* ==========================================================================
 * 7.09" six-color EPD (NT61522 x2) adapter -> ESP32-P4 GPIO mapping
 *
 * Adapter J2 is a 1x12 2.54 mm header. BS0/BS1 are tied high (4-wire SPI:
 * DC used, data on SI0 only). There is no GPIO-controlled EPD rail switch.
 *
 * EPD adapter J2  <->  ESP32-P4 GPIO
 * ---------------------------------------------------------------------------
 *  J2-1   +3V3    -> +3V3 (not a GPIO)
 *  J2-2   GND     -> GND
 *  J2-3   RST_N   -> GPIO32
 *  J2-4   BUSY_N  -> GPIO33
 *  J2-5   DC_X    -> GPIO46
 *  J2-6   CSB_M   -> GPIO47
 *  J2-7   CSB_S   -> GPIO48
 *  J2-8   SCL     -> GPIO51
 *  J2-9   SI0     -> GPIO52
 *  J2-10  SI1     -> GPIO53
 *  J2-11  SI2     -> GPIO1
 *  J2-12  SI3     -> GPIO2
 * ---------------------------------------------------------------------------
 *  Adjust these macros to match your own wiring before building.
 * ========================================================================== */

/* --- EPD 4-line SPI + control (mapping every J2 signal to a free GPIO) --- */
#define PIN_EPD_RST   32   /* J2-3  RST_N  */
#define PIN_EPD_BUSY  33   /* J2-4  BUSY_N */
#define PIN_EPD_DC    46   /* J2-5  DC_X   */
#define PIN_EPD_CS0   47   /* J2-6  CSB_M  (master / IC0) */
#define PIN_EPD_CS1   48   /* J2-7  CSB_S  (slave  / IC1) */
#define PIN_EPD_SCK   51   /* J2-8  SCL    */
#define PIN_EPD_D0    52   /* J2-9  SI0    */
#define PIN_EPD_D1    53   /* J2-10 SI1    */
#define PIN_EPD_D2    1    /* J2-11 SI2    */
#define PIN_EPD_D3    2    /* J2-12 SI3    */

/* --- TF/SD card (SDMMC slot 0, 4-bit), TF-123-ARP9H17 ---
 * CLK=43 CMD=44 D0=39 D1=40 D2=41 D3=42 (matches P4 SDMMC slot0 IOMUX).
 * The card-detect switch (SD_DET) is wired to GPIO45 on the schematic, but the
 * insertion-detect circuit is known-buggy, so we never read it; SD presence is
 * probed in software by initializing the card. */
#define PIN_SD_CLK    43
#define PIN_SD_CMD    44
#define PIN_SD_D0     39
#define PIN_SD_D1     40
#define PIN_SD_D2     41
#define PIN_SD_D3     42

/* No GPIO-controlled EPD rail switch on this adapter: J2-1 is fed directly
 * from +3V3. Only RST_N is used for reset; add an external load switch if a
 * hard power cycle is required. */
#define PIN_EPD_PWR   (-1)

/* --- BOOT button: hold >= 3 s to trigger a full-white EPD refresh ---
 * The BOOT key is on GPIO35, active low (internal pull-up). */
#define PIN_BOOT_BTN  35

/* --- Storage: internal FAT partition exposed over USB MSC ---
 * The "msc" partition serves two roles:
 *   1) a removable disk for the host to drop PNG/JPG files into;
 *   2) a local FATFS mount point the firmware reads from.
 * A FAT/FAT32 SD card, when present, can take over as the MSC medium at
 * runtime. Images are decoded in RAM and are never modified; no BIN is
 * written back to the volume. */
#define MSC_PARTITION_LABEL "msc"
#define MSC_MOUNT_POINT     "/msc"
