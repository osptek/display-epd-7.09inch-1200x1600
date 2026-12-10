#include <dirent.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#include "driver/gpio.h"

#include "board_pins.h"
#include "epd709.h"
#include "image_convert.h"
#include "storage.h"
#include "transfer.h"

static const char *TAG = "transfer";

#define TRANSFER_IDLE_MS        5000    /* real flash-write idle before we take over */
#define TRANSFER_SETTLE_MS      500     /* give the host time to see the eject */
#define TRANSFER_POLL_MS        100
#define TRANSFER_IGNORE_MS      1500    /* ignore metadata writes just after re-present */
#define TRANSFER_TASK_STACK     10240
#define EPD_BIN_BYTES           960000  /* 1200*1600/2, IC0 then IC1 */

/* BOOT button (long-press >= 3s -> full-white EPD refresh). */
#ifndef BOOT_BTN_ACTIVE_LEVEL
#define BOOT_BTN_ACTIVE_LEVEL   0       /* BOOT key pulls low when pressed */
#endif
#define BOOT_POLL_MS            20
#define BOOT_DEBOUNCE_MS        30
#define BOOT_HOLD_MS            3000
#define BUTTON_TASK_STACK       4096

/* SD/flash MSC medium hot-swap. */
#define MEDIA_POLL_MS           3000    /* probe SD presence/liveness every 3 s */
#define SD_LOST_THRESHOLD       2       /* consecutive failures before swapping back */

/* Persisted baseline: images already handled (name + size). A file copied by
   the host is detected by diffing against this list, independent of its
   modification time (Windows preserves the source mtime on copy). */
#define SNAP_MAX                32
#define SNAP_MAGIC              0x534E5032u /* "SNP2" */
#define SNAP_NS                 "imgsel"
#define SNAP_KEY                "base"

typedef struct {
    char name[96];
    uint32_t size;
    uint32_t mtime;
} snap_entry_t;

typedef struct {
    uint32_t magic;
    uint16_t count;
    snap_entry_t e[SNAP_MAX];
} snap_t;

static snap_t s_base;
static snap_t s_cur;
static bool s_epd_ready;
static uint8_t *s_bin;
static SemaphoreHandle_t s_epd_lock;   /* serializes epd_init + epd_show_buffer */
static uint8_t *s_white;               /* full-white BIN (960000 B, 0x11) */

static uint32_t s_next_media_poll_ms;  /* next 3 s SD probe deadline */
static int s_sd_fail_count;            /* consecutive SD liveness failures */

static bool has_image_ext(const char *name)
{
    const char *dot = strrchr(name, '.');
    if (dot == NULL) {
        return false;
    }
    return strcasecmp(dot, ".png") == 0 ||
           strcasecmp(dot, ".jpg") == 0 ||
           strcasecmp(dot, ".jpeg") == 0;
}

static bool is_jpeg(const char *name)
{
    const char *dot = strrchr(name, '.');
    if (dot == NULL) {
        return false;
    }
    return strcasecmp(dot, ".jpg") == 0 || strcasecmp(dot, ".jpeg") == 0;
}

static bool is_png(const char *name)
{
    const char *dot = strrchr(name, '.');
    return dot != NULL && strcasecmp(dot, ".png") == 0;
}

static bool snap_load(void)
{
    nvs_handle_t h;
    if (nvs_open(SNAP_NS, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t len = sizeof(s_base);
    esp_err_t err = nvs_get_blob(h, SNAP_KEY, &s_base, &len);
    nvs_close(h);
    return err == ESP_OK && len == sizeof(s_base) && s_base.magic == SNAP_MAGIC;
}

static void snap_save(void)
{
    s_base.magic = SNAP_MAGIC;
    nvs_handle_t h;
    if (nvs_open(SNAP_NS, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, SNAP_KEY, &s_base, sizeof(s_base));
    nvs_commit(h);
    nvs_close(h);
}

static void snap_scan(snap_t *s)
{
    s->magic = SNAP_MAGIC;
    s->count = 0;

    DIR *d = opendir(MSC_MOUNT_POINT);
    if (d == NULL) {
        ESP_LOGW(TAG, "opendir %s failed", MSC_MOUNT_POINT);
        return;
    }

    struct dirent *ent;
    while ((ent = readdir(d)) != NULL && s->count < SNAP_MAX) {
        if (ent->d_type == DT_DIR || !has_image_ext(ent->d_name)) {
            continue;
        }
        char full[512];
        int n = snprintf(full, sizeof(full), "%s/%s", MSC_MOUNT_POINT, ent->d_name);
        if (n < 0 || n >= (int)sizeof(full)) {
            continue;
        }
        struct stat st;
        if (stat(full, &st) != 0 || !S_ISREG(st.st_mode)) {
            continue;
        }
        size_t name_len = strlen(ent->d_name);
        if (name_len >= sizeof(s->e[0].name)) {
            continue;
        }
        memcpy(s->e[s->count].name, ent->d_name, name_len + 1);
        s->e[s->count].size = (uint32_t)st.st_size;
        s->e[s->count].mtime = (uint32_t)st.st_mtime;
        s->count++;
    }
    closedir(d);
}

static bool snap_has(const snap_t *s, const char *name, uint32_t size)
{
    for (uint16_t i = 0; i < s->count; i++) {
        if (s->e[i].size == size && strcasecmp(s->e[i].name, name) == 0) {
            return true;
        }
    }
    return false;
}

/* Pick the newest (by mtime) image in `cur` that is not in `base`
   (new name, or same name with a different size). */
static int find_new_in_snap(const snap_t *cur, const snap_t *base,
                            char *path, size_t path_len, long *out_size)
{
    int best = -1;
    uint32_t best_mtime = 0;

    for (uint16_t i = 0; i < cur->count; i++) {
        const snap_entry_t *e = &cur->e[i];
        if (snap_has(base, e->name, e->size)) {
            continue;
        }
        if (best < 0 || e->mtime > best_mtime ||
            (e->mtime == best_mtime &&
             strcasecmp(e->name, cur->e[best].name) > 0)) {
            best = (int)i;
            best_mtime = e->mtime;
        }
    }

    if (best < 0) {
        return -1;
    }
    snprintf(path, path_len, "%s/%s", MSC_MOUNT_POINT, cur->e[best].name);
    if (out_size != NULL) {
        *out_size = (long)cur->e[best].size;
    }
    return best;
}

/* Persist the new baseline from the snapshot taken before processing.
   Accept only the processed new file; any other new file (or one that
   failed to decode/refresh) stays out of the baseline so it is retried
   on the next boot/cycle instead of being silently swallowed. */
static void snap_commit(int processed_idx)
{
    uint16_t w = 0;
    for (uint16_t i = 0; i < s_cur.count; i++) {
        bool is_new = !snap_has(&s_base, s_cur.e[i].name, s_cur.e[i].size);
        if (is_new && (int)i != processed_idx) {
            continue;
        }
        if (w != i) {
            s_cur.e[w] = s_cur.e[i];
        }
        w++;
    }
    s_cur.count = w;
    s_cur.magic = SNAP_MAGIC;
    s_base = s_cur;
    snap_save();
}

static bool ensure_epd_ready(void)
{
    if (s_epd_ready) {
        return true;
    }
    if (!epd_init()) {
        ESP_LOGE(TAG, "epd_init failed");
        return false;
    }
    ESP_LOGI(TAG, "epd_init done");
    s_epd_ready = true;
    return true;
}

/* Serialize all EPD access (image refresh and BOOT white refresh) so the two
   tasks cannot drive the panel at the same time. */
static bool epd_show_locked(const uint8_t *buf, size_t len)
{
    if (s_epd_lock == NULL) {
        ESP_LOGE(TAG, "EPD lock not initialized");
        return false;
    }
    xSemaphoreTake(s_epd_lock, portMAX_DELAY);
    bool ok = false;
    if (!ensure_epd_ready()) {
        ESP_LOGE(TAG, "EPD not ready, skip refresh");
    } else {
        ESP_LOGI(TAG, "EPD refresh start (%u bytes) ...", (unsigned)len);
        int64_t t0 = esp_timer_get_time();
        ok = epd_show_buffer(buf, len);
        ESP_LOGI(TAG, "EPD refresh %s in %lld ms", ok ? "done" : "FAILED",
                 (long long)((esp_timer_get_time() - t0) / 1000));
    }
    xSemaphoreGive(s_epd_lock);
    return ok;
}

/* Full-white refresh via the BOOT button. */
static bool white_refresh(void)
{
    if (s_white == NULL) {
        s_white = (uint8_t *)heap_caps_malloc(EPD_BIN_BYTES,
                                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_white == NULL) {
            ESP_LOGE(TAG, "white buffer alloc failed");
            return false;
        }
    }
    memset(s_white, EPD_WHITE, EPD_BIN_BYTES); /* 0x11 = two white 4bpp pixels */
    return epd_show_locked(s_white, EPD_BIN_BYTES);
}

static bool process_image(const char *path)
{
    if (!is_jpeg(path) && !is_png(path)) {
        ESP_LOGW(TAG, "unsupported image; skipping %s", path);
        return false;
    }

    if (s_bin == NULL) {
        s_bin = (uint8_t *)heap_caps_malloc(EPD_BIN_BYTES,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_bin == NULL) {
            ESP_LOGE(TAG, "EPD bin buffer alloc failed");
            return false;
        }
    }

    bool ok = false;
    image_type_t type = image_detect_type(path);
    if (type == IMAGE_TYPE_JPEG) {
        ok = image_jpg_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
        if (!ok) {
            ESP_LOGW(TAG, "JPEG decode failed; retrying %s as PNG", path);
            ok = image_png_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
        }
    } else if (type == IMAGE_TYPE_PNG) {
        ok = image_png_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
        if (!ok) {
            ESP_LOGW(TAG, "PNG decode failed; retrying %s as JPEG", path);
            ok = image_jpg_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
        }
    } else {
        /* Unknown signature: try by extension, then the other decoder. */
        ESP_LOGW(TAG, "unknown image signature; trying by extension: %s", path);
        if (is_jpeg(path)) {
            ok = image_jpg_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
            if (!ok) {
                ok = image_png_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
            }
        } else {
            ok = image_png_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
            if (!ok) {
                ok = image_jpg_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
            }
        }
    }
    if (!ok) {
        ESP_LOGE(TAG, "image -> EPD BIN failed for %s", path);
        return false;
    }

    return epd_show_locked(s_bin, EPD_BIN_BYTES);
}

/* At boot: load the persisted baseline. If missing, capture the current
   directory (no refresh). If present, process any image added before a reset. */
static void boot_check(void)
{
    if (!storage_msc_mount(false)) {
        return;
    }

    bool have_base = snap_load();
    snap_scan(&s_cur);
    if (!have_base) {
        s_base = s_cur;
        snap_save();
        ESP_LOGI(TAG, "baseline captured (%u images); copy a new image to refresh",
                 (unsigned)s_base.count);
    } else {
        char path[512] = {0};
        long size = 0;
        int idx = find_new_in_snap(&s_cur, &s_base, path, sizeof(path), &size);
        if (idx >= 0) {
            ESP_LOGI(TAG, "boot: unprocessed image %s (%ld bytes)", path, size);
            if (!process_image(path)) {
                idx = -1;
            }
        } else {
            ESP_LOGI(TAG, "boot: no new image");
        }
        snap_commit(idx);
    }

    storage_msc_mount(true);
}

/* Called by storage_msc_activate() while the new medium is mounted at APP,
   before it is re-presented to the host: rebuild the directory baseline so
   pre-existing files on the new medium do not auto-refresh. */
static void rebaseline_after_switch(void *arg)
{
    (void)arg;
    snap_scan(&s_cur);
    s_base = s_cur;
    snap_save();
    ESP_LOGI(TAG, "baseline rebuilt for new medium (%u images)", (unsigned)s_base.count);
}

/* Poll the SD slot every MEDIA_POLL_MS and swap the MSC medium when a card is
   inserted (while on flash) or lost (while on SD). Returns true if a switch
   was attempted so the caller can reset its host-activity tracking. */
static bool media_poll(uint32_t now_ms, bool host_busy)
{
    if ((int32_t)(now_ms - s_next_media_poll_ms) < 0) {
        return false;
    }
    s_next_media_poll_ms = now_ms + MEDIA_POLL_MS;

    if (storage_msc_medium() == STORAGE_MEDIUM_FLASH) {
        if (storage_sd_try_mount()) {
            if (host_busy) {
                /* Do not yank the flash volume mid-write; retry when idle. */
                return false;
            }
            ESP_LOGI(TAG, "SD card inserted -> switching MSC medium to SD");
            bool ok = storage_msc_activate(STORAGE_MEDIUM_SD, rebaseline_after_switch, NULL);
            ESP_LOGI(TAG, "medium switch %s", ok ? "done (SD)" : "rolled back (flash)");
            s_sd_fail_count = 0;
            return true;
        }
    } else {
        if (storage_sd_alive()) {
            s_sd_fail_count = 0;
        } else if (++s_sd_fail_count >= SD_LOST_THRESHOLD) {
            s_sd_fail_count = 0;
            ESP_LOGW(TAG, "SD card lost -> switching MSC medium to FLASH");
            storage_msc_activate(STORAGE_MEDIUM_FLASH, rebaseline_after_switch, NULL);
            return true;
        }
    }
    return false;
}

static void transfer_task(void *arg)
{
    (void)arg;

    boot_check();

    s_next_media_poll_ms = (uint32_t)(esp_timer_get_time() / 1000) + MEDIA_POLL_MS;

    uint32_t seen = storage_msc_write_count();
    uint32_t last_ms = 0;
    uint32_t ignore_until_ms = 0;
    bool armed = false;

    ESP_LOGI(TAG, "watching %s for host writes (idle %d ms)", MSC_MOUNT_POINT,
             TRANSFER_IDLE_MS);

    for (;;) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        uint32_t count = storage_msc_write_count();

        bool host_busy = armed || (count != seen);
        if (media_poll(now_ms, host_busy)) {
            /* Medium changed: reset host-activity tracking and re-arm. */
            seen = storage_msc_write_count();
            now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            last_ms = now_ms;
            ignore_until_ms = now_ms + TRANSFER_IGNORE_MS;
            armed = false;
            vTaskDelay(pdMS_TO_TICKS(TRANSFER_POLL_MS));
            continue;
        }

        if (count != seen) {
            seen = count;
            last_ms = now_ms;
            if (now_ms >= ignore_until_ms) {
                armed = true;
            }
        }

        if (armed && (uint32_t)(now_ms - last_ms) >= TRANSFER_IDLE_MS) {
            armed = false;
            ESP_LOGI(TAG, "host idle %u ms (%u writes): ejecting medium",
                     (unsigned)(now_ms - last_ms), (unsigned)count);

            if (storage_msc_mount(false)) {
                vTaskDelay(pdMS_TO_TICKS(TRANSFER_SETTLE_MS));

                char path[512] = {0};
                long size = 0;
                snap_scan(&s_cur);
                int idx = find_new_in_snap(&s_cur, &s_base, path, sizeof(path), &size);
                if (idx < 0) {
                    /* A final FAT/dir write may land just after the first scan. */
                    vTaskDelay(pdMS_TO_TICKS(500));
                    snap_scan(&s_cur);
                    idx = find_new_in_snap(&s_cur, &s_base, path, sizeof(path), &size);
                }
                if (idx >= 0) {
                    ESP_LOGI(TAG, "new image: %s (%ld bytes)", path, size);
                    if (!process_image(path)) {
                        idx = -1;
                    }
                } else {
                    ESP_LOGW(TAG, "no new image after host writes");
                }

                snap_commit(idx);

                vTaskDelay(pdMS_TO_TICKS(50));
                storage_msc_mount(true);

                seen = storage_msc_write_count();
                now_ms = (uint32_t)(esp_timer_get_time() / 1000);
                ignore_until_ms = now_ms + TRANSFER_IGNORE_MS;
                last_ms = now_ms;
                ESP_LOGI(TAG, "medium re-presented to host");
            } else {
                ESP_LOGE(TAG, "eject (mount to APP) failed");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(TRANSFER_POLL_MS));
    }
}

/* Poll GPIO35. A held BOOT key fires exactly one white refresh per press: the
   trigger is latched (`fired`) so holding through/after the refresh does not
   repeat it; releasing re-arms for the next long press (>= 3 s). */
static void button_task(void *arg)
{
    (void)arg;

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_BOOT_BTN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = (BOOT_BTN_ACTIVE_LEVEL == 0) ? GPIO_PULLUP_ENABLE
                                                   : GPIO_PULLUP_DISABLE,
        .pull_down_en = (BOOT_BTN_ACTIVE_LEVEL == 0) ? GPIO_PULLDOWN_DISABLE
                                                     : GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BOOT gpio config failed: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "BOOT button on GPIO%d (hold >= %d ms -> white refresh)",
             PIN_BOOT_BTN, BOOT_HOLD_MS);

    bool stable_active = false; /* debounced pressed state */
    bool fired = false;         /* this press already triggered a refresh */
    int64_t change_ms = 0;      /* raw level last changed */
    int64_t press_ms = 0;

    for (;;) {
        int raw = gpio_get_level(PIN_BOOT_BTN);
        bool raw_active = (raw == BOOT_BTN_ACTIVE_LEVEL);
        int64_t now = esp_timer_get_time() / 1000;

        if (raw_active != stable_active) {
            if (change_ms == 0) {
                change_ms = now;
            } else if (now - change_ms >= BOOT_DEBOUNCE_MS) {
                stable_active = raw_active;
                change_ms = 0;
                fired = false;
                if (stable_active) {
                    press_ms = now;
                    ESP_LOGI(TAG, "BOOT pressed");
                } else {
                    ESP_LOGI(TAG, "BOOT released (re-armed)");
                }
            }
        } else {
            change_ms = 0;
        }

        if (stable_active && !fired && (now - press_ms) >= BOOT_HOLD_MS) {
            fired = true; /* latch before the blocking refresh */
            ESP_LOGI(TAG, "BOOT held %d ms -> white refresh", BOOT_HOLD_MS);
            if (white_refresh()) {
                ESP_LOGI(TAG, "white refresh done; waiting for release");
            } else {
                ESP_LOGE(TAG, "white refresh failed");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_MS));
    }
}

void transfer_start(void)
{
    if (s_epd_lock == NULL) {
        s_epd_lock = xSemaphoreCreateMutex();
        if (s_epd_lock == NULL) {
            ESP_LOGE(TAG, "create EPD mutex failed");
        }
    }

    BaseType_t ok = xTaskCreate(transfer_task, "transfer", TRANSFER_TASK_STACK,
                                NULL, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "create transfer task failed");
    }

    ok = xTaskCreate(button_task, "button", BUTTON_TASK_STACK, NULL, 4, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "create button task failed");
    }
}
