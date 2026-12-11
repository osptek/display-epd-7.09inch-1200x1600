#include <dirent.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <strings.h>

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

#define EPD_BIN_BYTES       960000  /* 1200*1600/2, IC0 then IC1 */
#define BTN_POLL_MS         20
#define BTN_DEBOUNCE_MS     30
#define BOOT_HOLD_MS        3000    /* BOOT: white refresh */
#define PUSH_HOLD_MS        1500    /* EC11 push: next image */
#define BUTTON_TASK_STACK   10240

#define NVS_NS              "imgframe"
#define NVS_KEY_LAST        "last"
#define NAME_MAX_LEN        128

static bool s_epd_ready;
static uint8_t *s_bin;
static SemaphoreHandle_t s_epd_lock;
static uint8_t *s_white;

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
    bool ok = epd_show_locked(s_white, EPD_BIN_BYTES);
    free(s_white); /* give the PSRAM back for image decoding */
    s_white = NULL;
    return ok;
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
    if (type == IMAGE_TYPE_PNG) {
        ok = image_png_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
    } else if (type == IMAGE_TYPE_JPEG) {
        ok = image_jpg_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
    } else {
        /* Unknown signature: try by extension, then the other decoder. */
        ESP_LOGW(TAG, "unknown image signature; trying by extension: %s", path);
        if (is_jpeg(path)) {
            ok = image_jpg_to_epd_bin(path, s_bin, EPD_BIN_BYTES) ||
                 image_png_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
        } else {
            ok = image_png_to_epd_bin(path, s_bin, EPD_BIN_BYTES) ||
                 image_jpg_to_epd_bin(path, s_bin, EPD_BIN_BYTES);
        }
    }
    if (!ok) {
        ESP_LOGE(TAG, "image -> EPD BIN failed for %s", path);
        return false;
    }

    return epd_show_locked(s_bin, EPD_BIN_BYTES);
}


static bool last_load(char *name, size_t len)
{
    nvs_handle_t h;
    name[0] = '\0';
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_get_str(h, NVS_KEY_LAST, name, &len);
    nvs_close(h);
    return err == ESP_OK;
}

static void last_save(const char *name)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_str(h, NVS_KEY_LAST, name);
    nvs_commit(h);
    nvs_close(h);
}

/* Pick the image whose name sorts right after `last` (case-insensitive);
   wrap to the smallest name when there is none. Returns false if the volume
   holds no image. */
static bool pick_next_image(const char *last, char *out, size_t out_len)
{
    DIR *d = opendir(SD_MOUNT_POINT);
    if (d == NULL) {
        ESP_LOGE(TAG, "opendir %s failed", SD_MOUNT_POINT);
        return false;
    }

    char after[NAME_MAX_LEN] = "";  /* smallest name > last */
    char first[NAME_MAX_LEN] = "";  /* smallest name overall */
    bool have_after = false, have_first = false;

    struct dirent *ent;
    while ((ent = readdir(d)) != NULL) {
        if (ent->d_type == DT_DIR || !has_image_ext(ent->d_name) ||
            strlen(ent->d_name) >= NAME_MAX_LEN) {
            continue;
        }
        const char *n = ent->d_name;
        if (n[0] == '.') {
            continue; /* macOS ._xxx resource forks etc. */
        }
        if (!have_first || strcasecmp(n, first) < 0) {
            strcpy(first, n);
            have_first = true;
        }
        if (strcasecmp(n, last) > 0 && (!have_after || strcasecmp(n, after) < 0)) {
            strcpy(after, n);
            have_after = true;
        }
    }
    closedir(d);

    if (!have_first) {
        return false;
    }
    snprintf(out, out_len, "%s/%s", SD_MOUNT_POINT, have_after ? after : first);
    return true;
}

static void show_next_image(void)
{
    if (!storage_sd_mount()) {
        ESP_LOGE(TAG, "no usable SD card (FAT/FAT32)");
        return;
    }

    char last[NAME_MAX_LEN];
    last_load(last, sizeof(last));

    char path[NAME_MAX_LEN + 16];
    if (!pick_next_image(last, path, sizeof(path))) {
        ESP_LOGW(TAG, "no .jpg/.jpeg/.png image in %s", SD_MOUNT_POINT);
        storage_sd_unmount();
        return;
    }

    ESP_LOGI(TAG, "showing %s", path);
    bool ok = process_image(path);
    /* Remember the name even on failure so a bad file does not block the
       next press. */
    last_save(strrchr(path, '/') + 1);
    if (!ok) {
        ESP_LOGE(TAG, "failed to display %s (press again for the next image)", path);
    }
    storage_sd_unmount();
}

typedef struct {
    int pin;
    int hold_ms;
    const char *name;
    void (*action)(void);
    bool stable_active;
    bool fired;
    int64_t change_ms;
    int64_t press_ms;
} button_t;

static void white_action(void)
{
    if (!white_refresh()) {
        ESP_LOGE(TAG, "white refresh failed");
    }
}

static void button_poll(button_t *b, int64_t now)
{
    bool raw_active = (gpio_get_level(b->pin) == 0);

    if (raw_active != b->stable_active) {
        if (b->change_ms == 0) {
            b->change_ms = now;
        } else if (now - b->change_ms >= BTN_DEBOUNCE_MS) {
            b->stable_active = raw_active;
            b->change_ms = 0;
            b->fired = false;
            if (raw_active) {
                b->press_ms = now;
            }
        }
    } else {
        b->change_ms = 0;
    }

    /* One action per press: latched until the button is released. */
    if (b->stable_active && !b->fired && (now - b->press_ms) >= b->hold_ms) {
        b->fired = true;
        ESP_LOGI(TAG, "%s held %d ms", b->name, b->hold_ms);
        b->action();
        ESP_LOGI(TAG, "%s done; release to re-arm", b->name);
    }
}

static void button_task(void *arg)
{
    (void)arg;
    button_t btns[] = {
        { .pin = PIN_EC11_PUSH, .hold_ms = PUSH_HOLD_MS, .name = "EC11 push",
          .action = show_next_image },
        { .pin = PIN_BOOT_BTN, .hold_ms = BOOT_HOLD_MS, .name = "BOOT",
          .action = white_action },
    };

    for (size_t i = 0; i < sizeof(btns) / sizeof(btns[0]); i++) {
        gpio_config_t io = {
            .pin_bit_mask = 1ULL << btns[i].pin,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&io);
    }
    ESP_LOGI(TAG, "EC11 push GPIO%d: hold %d ms -> next image; BOOT GPIO%d: hold %d ms -> white",
             PIN_EC11_PUSH, PUSH_HOLD_MS, PIN_BOOT_BTN, BOOT_HOLD_MS);

    for (;;) {
        int64_t now = esp_timer_get_time() / 1000;
        for (size_t i = 0; i < sizeof(btns) / sizeof(btns[0]); i++) {
            button_poll(&btns[i], now);
        }
        vTaskDelay(pdMS_TO_TICKS(BTN_POLL_MS));
    }
}

void transfer_start(void)
{
    s_epd_lock = xSemaphoreCreateMutex();
    if (s_epd_lock == NULL ||
        xTaskCreate(button_task, "button", BUTTON_TASK_STACK, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "create button task failed");
    }
}
