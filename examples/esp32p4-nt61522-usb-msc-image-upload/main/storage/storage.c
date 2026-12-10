#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "wear_levelling.h"

#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_msc.h"

#include "board_pins.h"
#include "epd709.h"
#include "storage.h"

/* S4: USB high-speed Mass Storage Class. The exposed medium is either the
   14MB internal "msc" partition (wear-levelling + FAT) or an inserted SD card
   (SDMMC slot 0, 4-bit). Only one medium is exposed at a time.
   SD presence is probed in software; the board's SD_DET/GPIO45 is not used. */

static const char *TAG = "storage";

static wl_handle_t s_wl = WL_INVALID_HANDLE;
static tinyusb_msc_storage_handle_t s_storage = NULL;
static storage_medium_t s_medium = STORAGE_MEDIUM_FLASH;

static sdmmc_host_t s_host;
static sdmmc_card_t *s_card = NULL;
static bool s_sd_host_ready = false;
static bool s_card_fat_ok = false;

/* Serializes SDMMC bus access between the USB host MSC callbacks (read10 /
   write10) and the app-side liveness probe (CMD13). */
static SemaphoreHandle_t s_sd_io_lock = NULL;

/* S5/S9: host write activity. The esp_tinyusb MSC backend normally defers
   WRITE(10) through a single shared buffer; this project's local component
   copy is patched to write synchronously through its medium layer (which
   performs erase+write and holds the storage mux). Intercept the callback
   only for timestamps/counting (and to guard the SD bus). */
static volatile uint32_t s_host_write_count;
static volatile uint32_t s_host_write_ms;

int32_t __real_tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset,
                                 void *buffer, uint32_t bufsize);

int32_t __wrap_tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset,
                                 void *buffer, uint32_t bufsize)
{
    if (s_sd_io_lock != NULL) {
        xSemaphoreTake(s_sd_io_lock, portMAX_DELAY);
    }
    int32_t ret = __real_tud_msc_read10_cb(lun, lba, offset, buffer, bufsize);
    if (s_sd_io_lock != NULL) {
        xSemaphoreGive(s_sd_io_lock);
    }
    return ret;
}

int32_t __real_tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset,
                                  uint8_t *buffer, uint32_t bufsize);

int32_t __wrap_tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset,
                                  uint8_t *buffer, uint32_t bufsize)
{
    s_host_write_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_host_write_count++;
    if (s_sd_io_lock != NULL) {
        xSemaphoreTake(s_sd_io_lock, portMAX_DELAY);
    }
    int32_t ret = __real_tud_msc_write10_cb(lun, lba, offset, buffer, bufsize);
    if (s_sd_io_lock != NULL) {
        xSemaphoreGive(s_sd_io_lock);
    }
    return ret;
}

/* Track the wear-levelling write completion as well; callers wait for the
   real flash writes to drain before taking ownership of the volume. */
esp_err_t __real_wl_write(wl_handle_t handle, size_t dest_addr, const void *src, size_t size);

esp_err_t __wrap_wl_write(wl_handle_t handle, size_t dest_addr, const void *src, size_t size)
{
    esp_err_t err = __real_wl_write(handle, dest_addr, src, size);
    s_host_write_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_host_write_count++;
    return err;
}

esp_err_t __real_wl_erase_range(wl_handle_t handle, size_t start_addr, size_t size);

esp_err_t __wrap_wl_erase_range(wl_handle_t handle, size_t start_addr, size_t size)
{
    esp_err_t err = __real_wl_erase_range(handle, start_addr, size);
    s_host_write_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_host_write_count++;
    return err;
}

uint32_t storage_msc_write_count(void)
{
    return s_host_write_count;
}

uint32_t storage_msc_last_write_ms(void)
{
    return s_host_write_ms;
}

storage_medium_t storage_msc_medium(void)
{
    return s_medium;
}

static void msc_event_cb(tinyusb_msc_storage_handle_t handle, tinyusb_msc_event_t *event, void *arg)
{
    (void)handle;
    (void)arg;
    switch (event->id) {
    case TINYUSB_MSC_EVENT_MOUNT_START:
        ESP_LOGI(TAG, "msc event: mount start");
        break;
    case TINYUSB_MSC_EVENT_MOUNT_COMPLETE:
        ESP_LOGI(TAG, "msc event: mount complete (%s)",
                 event->mount_point == TINYUSB_MSC_STORAGE_MOUNT_USB ? "USB" : "APP");
        break;
    case TINYUSB_MSC_EVENT_MOUNT_FAILED:
        ESP_LOGE(TAG, "msc event: mount failed");
        break;
    case TINYUSB_MSC_EVENT_FORMAT_REQUIRED:
        ESP_LOGW(TAG, "msc event: format required");
        break;
    default:
        break;
    }
}

static void tusb_event_cb(tinyusb_event_t *event, void *arg)
{
    (void)arg;
    switch (event->id) {
    case TINYUSB_EVENT_ATTACHED:
        ESP_LOGI(TAG, "usb: attached (host enumerated)");
        break;
    case TINYUSB_EVENT_DETACHED:
        ESP_LOGW(TAG, "usb: detached");
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ */
/* SD card                                                             */
/* ------------------------------------------------------------------ */

static bool sd_host_init_once(void)
{
    if (s_sd_host_ready) {
        return true;
    }

    s_host = (sdmmc_host_t)SDMMC_HOST_DEFAULT();
    s_host.slot = SDMMC_HOST_SLOT_0;
    s_host.max_freq_khz = SDMMC_FREQ_DEFAULT;

    esp_err_t err = sdmmc_host_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "sdmmc_host_init failed: %s", esp_err_to_name(err));
        return false;
    }

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4;
    slot.clk = PIN_SD_CLK;
    slot.cmd = PIN_SD_CMD;
    slot.d0 = PIN_SD_D0;
    slot.d1 = PIN_SD_D1;
    slot.d2 = PIN_SD_D2;
    slot.d3 = PIN_SD_D3;
    slot.d4 = GPIO_NUM_NC;
    slot.d5 = GPIO_NUM_NC;
    slot.d6 = GPIO_NUM_NC;
    slot.d7 = GPIO_NUM_NC;
    slot.cd = GPIO_NUM_NC; /* SD_DET/GPIO45 is not used */
    slot.wp = GPIO_NUM_NC;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    err = sdmmc_host_init_slot(SDMMC_HOST_SLOT_0, &slot);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "sdmmc_host_init_slot failed: %s", esp_err_to_name(err));
        sdmmc_host_deinit();
        return false;
    }

    s_sd_host_ready = true;
    return true;
}

/* Check a single 512-byte sector for a FAT/FAT32 BPB. */
static bool fat_bpb_ok(const uint8_t *sec, const char **why)
{
    if (sec[510] != 0x55 || sec[511] != 0xAA) {
        *why = "no 0x55AA";
        return false;
    }
    if (memcmp(&sec[3], "EXFAT   ", 8) == 0) {
        *why = "exFAT";
        return false;
    }
    if (memcmp(&sec[3], "NTFS    ", 8) == 0) {
        *why = "NTFS";
        return false;
    }
    uint16_t bps = (uint16_t)(sec[11] | (sec[12] << 8));
    uint8_t spc = sec[13];
    if (bps != 512 && bps != 1024 && bps != 2048 && bps != 4096) {
        *why = "bad bytes/sector";
        return false;
    }
    if (spc == 0 || (spc & (spc - 1)) != 0) {
        *why = "bad sectors/cluster";
        return false;
    }
    *why = NULL;
    return true;
}

/* Validate that the card carries a FAT/FAT32 filesystem, without mounting it.
   Handles both "superfloppy" (BPB at LBA 0) and MBR-partitioned cards. */
static bool sd_is_fat(sdmmc_card_t *card)
{
    static uint8_t sec[512] __attribute__((aligned(4)));
    esp_err_t err = sdmmc_read_sectors(card, sec, 0, 1);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD read sector0 failed: %s", esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "SD LBA0: %02x %02x %02x %02x %02x %02x %02x %02x type='%.8s' sig=%02x%02x",
             sec[0], sec[1], sec[2], sec[3], sec[4], sec[5], sec[6], sec[7],
             (const char *)&sec[3], sec[510], sec[511]);

    const char *why = NULL;
    if (fat_bpb_ok(sec, &why)) {
        return true;
    }
    if (why != NULL && (strcmp(why, "exFAT") == 0 || strcmp(why, "NTFS") == 0)) {
        ESP_LOGW(TAG, "SD card is %s (not supported); format as FAT32", why);
        return false;
    }

    /* Not a bare FAT volume: try an MBR partition table (4 entries at 0x1BE). */
    if (sec[510] == 0x55 && sec[511] == 0xAA) {
        for (int i = 0; i < 4; i++) {
            const uint8_t *e = &sec[0x1BE + i * 16];
            uint8_t type = e[4];
            uint32_t lba = (uint32_t)e[8] | ((uint32_t)e[9] << 8) |
                           ((uint32_t)e[10] << 16) | ((uint32_t)e[11] << 24);
            if (type == 0 || lba == 0) {
                continue;
            }
            ESP_LOGI(TAG, "SD MBR part%d type=0x%02x lba=%u", i, type, (unsigned)lba);
            if (sdmmc_read_sectors(card, sec, lba, 1) != ESP_OK) {
                continue;
            }
            ESP_LOGI(TAG, "SD part%d LBA%u: %02x %02x %02x %02x type='%.8s' sig=%02x%02x",
                     i, (unsigned)lba, sec[0], sec[1], sec[2], sec[3],
                     (const char *)&sec[3], sec[510], sec[511]);
            const char *why2 = NULL;
            if (fat_bpb_ok(sec, &why2)) {
                ESP_LOGI(TAG, "SD: FAT/FAT32 found in MBR partition %d", i);
                return true;
            }
            if (why2 != NULL) {
                ESP_LOGW(TAG, "SD part%d: %s", i, why2);
            }
        }
    }

    ESP_LOGW(TAG, "SD: no usable FAT/FAT32 found (%s)", why != NULL ? why : "unknown");
    return false;
}

bool storage_sd_try_mount(void)
{
    if (s_card != NULL) {
        /* Already have a card handle: check it is still there. */
        if (!storage_sd_alive()) {
            ESP_LOGW(TAG, "SD card removed; will re-probe on next insertion");
            free(s_card);
            s_card = NULL;
            s_card_fat_ok = false;
            if (s_sd_host_ready) {
                sdmmc_host_deinit();
                s_sd_host_ready = false;
            }
            return false;
        }
        return s_card_fat_ok;
    }
    if (!sd_host_init_once()) {
        return false;
    }

    sdmmc_card_t *card = (sdmmc_card_t *)calloc(1, sizeof(sdmmc_card_t));
    if (card == NULL) {
        ESP_LOGE(TAG, "SD card struct alloc failed");
        return false;
    }
    esp_err_t err = sdmmc_card_init(&s_host, card);
    if (err != ESP_OK) {
        free(card);
        return false;
    }

    char name[9] = {0};
    memcpy(name, card->cid.name, 8);
    ESP_LOGI(TAG, "SD card detected: %s, %u MB, %u B/sector", name,
             (unsigned)(((uint64_t)card->csd.capacity * card->csd.sector_size) / (1024 * 1024)),
             (unsigned)card->csd.sector_size);

    s_card = card;
    s_card_fat_ok = sd_is_fat(card);
    if (!s_card_fat_ok) {
        ESP_LOGW(TAG, "SD card present but not usable FAT/FAT32; keeping flash medium");
    }
    return s_card_fat_ok;
}

bool storage_sd_alive(void)
{
    if (s_card == NULL) {
        return false;
    }
    if (s_sd_io_lock != NULL) {
        xSemaphoreTake(s_sd_io_lock, portMAX_DELAY);
    }
    bool ok = (sdmmc_get_status(s_card) == ESP_OK);
    if (s_sd_io_lock != NULL) {
        xSemaphoreGive(s_sd_io_lock);
    }
    return ok;
}

/* ------------------------------------------------------------------ */
/* MSC storage creation / switching                                    */
/* ------------------------------------------------------------------ */

static const esp_partition_t *msc_partition(void)
{
    return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT,
                                    MSC_PARTITION_LABEL);
}

static bool flash_wl_ensure(void)
{
    if (s_wl != WL_INVALID_HANDLE) {
        return true;
    }
    const esp_partition_t *part = msc_partition();
    if (part == NULL) {
        ESP_LOGE(TAG, "partition '%s' not found", MSC_PARTITION_LABEL);
        return false;
    }
    esp_err_t err = wl_mount(part, &s_wl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "wl_mount failed: %s", esp_err_to_name(err));
        s_wl = WL_INVALID_HANDLE;
        return false;
    }
    return true;
}

static esp_err_t create_storage(storage_medium_t medium, tinyusb_msc_mount_point_t mount_point)
{
    tinyusb_msc_storage_config_t cfg = {0};
    cfg.fat_fs.base_path = MSC_MOUNT_POINT;
    cfg.fat_fs.config.max_files = 8;
    cfg.fat_fs.config.allocation_unit_size = 4096;
    cfg.mount_point = mount_point;

    if (medium == STORAGE_MEDIUM_SD) {
        if (s_card == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
        cfg.medium.card = s_card;
        cfg.fat_fs.config.format_if_mount_failed = false;
        cfg.fat_fs.do_not_format = true;
        cfg.fat_fs.format_flags = 0;
        return tinyusb_msc_new_storage_sdmmc(&cfg, &s_storage);
    }

    if (!flash_wl_ensure()) {
        return ESP_FAIL;
    }
    cfg.medium.wl_handle = s_wl;
    cfg.fat_fs.config.format_if_mount_failed = true;
    cfg.fat_fs.do_not_format = false;
    cfg.fat_fs.format_flags = 0;
    return tinyusb_msc_new_storage_spiflash(&cfg, &s_storage);
}

static void usb_detach(void)
{
    ESP_LOGI(TAG, "usb: detaching to swap medium ...");
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(300));
}

static void usb_attach(void)
{
    tud_connect();
    vTaskDelay(pdMS_TO_TICKS(300));
}

bool storage_msc_start(void)
{
    if (s_sd_io_lock == NULL) {
        s_sd_io_lock = xSemaphoreCreateMutex();
    }

    /* Disable the component's automatic mount-to-USB/APP on host connect and
       disconnect: this app orchestrates medium ownership itself, and the auto
       path raced the transfer task's APP-mode FAT access (tud_mount_cb from
       mscd_open forced a mount-to-USB mid-scan, tripping _lock_close and
       stealing the mount point). */
    tinyusb_msc_driver_config_t drv_cfg = {0};
    drv_cfg.user_flags.auto_mount_off = 1;
    drv_cfg.callback = msc_event_cb;
    drv_cfg.callback_arg = NULL;
    esp_err_t err = tinyusb_msc_install_driver(&drv_cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "tinyusb_msc_install_driver failed: %s", esp_err_to_name(err));
        return false;
    }

    /* Boot medium: SD card if a usable FAT card is inserted, else flash. */
    bool use_sd = storage_sd_try_mount();
    if (use_sd) {
        err = create_storage(STORAGE_MEDIUM_SD, TINYUSB_MSC_STORAGE_MOUNT_USB);
        if (err == ESP_OK) {
            s_medium = STORAGE_MEDIUM_SD;
            ESP_LOGI(TAG, "MSC medium: SD card");
        } else {
            ESP_LOGE(TAG, "SD storage create failed (%s); falling back to flash",
                     esp_err_to_name(err));
            free(s_card);
            s_card = NULL;
            use_sd = false;
        }
    }

    if (!use_sd) {
        if (!flash_wl_ensure()) {
            return false;
        }
        err = create_storage(STORAGE_MEDIUM_FLASH, TINYUSB_MSC_STORAGE_MOUNT_USB);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "new_storage_spiflash failed: %s", esp_err_to_name(err));
            return false;
        }
        s_medium = STORAGE_MEDIUM_FLASH;
        ESP_LOGI(TAG, "MSC medium: internal flash");
    }

    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG(tusb_event_cb);
    err = tinyusb_driver_install(&tusb_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_driver_install failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "USB MSC started, %s exposed to host",
             s_medium == STORAGE_MEDIUM_SD ? "SD card" : MSC_PARTITION_LABEL);
    return true;
}

bool storage_msc_mount(bool to_usb)
{
    if (s_storage == NULL) {
        return false;
    }
    tinyusb_msc_mount_point_t mp = to_usb ? TINYUSB_MSC_STORAGE_MOUNT_USB
                                          : TINYUSB_MSC_STORAGE_MOUNT_APP;
    esp_err_t err = tinyusb_msc_set_storage_mount_point(s_storage, mp);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set mount point failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

bool storage_msc_activate(storage_medium_t target, void (*ready)(void *), void *arg)
{
    if (s_storage == NULL) {
        ESP_LOGE(TAG, "activate: MSC not started");
        return false;
    }

    ESP_LOGI(TAG, "switching MSC medium to %s ...", target == STORAGE_MEDIUM_SD ? "SD" : "flash");
    usb_detach();

    /* Stop any in-flight host callback before deleting the LUN. */
    if (s_sd_io_lock != NULL) {
        xSemaphoreTake(s_sd_io_lock, portMAX_DELAY);
    }
    esp_err_t err = tinyusb_msc_delete_storage(s_storage);
    if (s_sd_io_lock != NULL) {
        xSemaphoreGive(s_sd_io_lock);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "delete storage failed: %s", esp_err_to_name(err));
    }
    s_storage = NULL;

    bool requested_ok = false;
    if (target == STORAGE_MEDIUM_SD && s_card != NULL) {
        err = create_storage(STORAGE_MEDIUM_SD, TINYUSB_MSC_STORAGE_MOUNT_APP);
        if (err == ESP_OK) {
            s_medium = STORAGE_MEDIUM_SD;
            requested_ok = true;
        } else {
            ESP_LOGE(TAG, "SD storage create failed (%s); rolling back to flash",
                     esp_err_to_name(err));
        }
    }

    if (!requested_ok) {
        if (target == STORAGE_MEDIUM_FLASH && s_card != NULL) {
            free(s_card);
            s_card = NULL;
            s_card_fat_ok = false;
            if (s_sd_host_ready) {
                sdmmc_host_deinit();
                s_sd_host_ready = false;
            }
        }
        err = create_storage(STORAGE_MEDIUM_FLASH, TINYUSB_MSC_STORAGE_MOUNT_APP);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "flash storage create failed: %s", esp_err_to_name(err));
            return false;
        }
        s_medium = STORAGE_MEDIUM_FLASH;
    }

    /* Let the caller rebuild its directory baseline while mounted at APP. */
    if (ready != NULL) {
        ready(arg);
    }

    if (s_storage != NULL) {
        tinyusb_msc_set_storage_mount_point(s_storage, TINYUSB_MSC_STORAGE_MOUNT_USB);
    }
    usb_attach();

    ESP_LOGI(TAG, "MSC medium now: %s", s_medium == STORAGE_MEDIUM_SD ? "SD card" : "internal flash");
    return requested_ok;
}

bool storage_write_test_bin_if_missing(const char *path)
{
    if (path == NULL) {
        return false;
    }

    const long expected = 960000; /* 2 x 600x1600 4bpp */

    FILE *probe = fopen(path, "rb");
    if (probe != NULL) {
        fseek(probe, 0, SEEK_END);
        long size = ftell(probe);
        fclose(probe);
        if (size == expected) {
            ESP_LOGI(TAG, "%s ok (%ld bytes)", path, size);
            return true;
        }
        ESP_LOGW(TAG, "%s size %ld != %ld, regenerating", path, size, expected);
    }

    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        ESP_LOGE(TAG, "create %s failed", path);
        return false;
    }

    uint8_t row[300];
    for (int ic = 0; ic < 2; ic++) {
        for (int y = 0; y < 1600; y++) {
            memset(row, EPD_WHITE, sizeof(row));
            if (y >= 400 && y < 1200) {
                memset(row + 75, EPD_BLACK, 150);
            }
            if (fwrite(row, 1, sizeof(row), f) != sizeof(row)) {
                ESP_LOGE(TAG, "write %s failed", path);
                fclose(f);
                return false;
            }
        }
    }
    fclose(f);
    ESP_LOGI(TAG, "generated test BIN %s", path);
    return true;
}
