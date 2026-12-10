/*
 * SPDX-FileCopyrightText: Copyright 2026 OSPTEK
 * SPDX-License-Identifier: CC-BY-4.0
 *
 * https://github.com/osptek
 */

#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"

#include "board_pins.h"
#include "storage.h"
#include "transfer.h"

static const char *TAG = "epd709-app";

static void log_pin_map(void)
{
    ESP_LOGI(TAG, "7.09\" EPD via adapter J2 -> ESP32-P4 GPIO:");
    ESP_LOGI(TAG, "  RST_N=%d BUSY_N=%d DC=%d", PIN_EPD_RST, PIN_EPD_BUSY, PIN_EPD_DC);
    ESP_LOGI(TAG, "  CSB_M=%d CSB_S=%d SCL=%d", PIN_EPD_CS0, PIN_EPD_CS1, PIN_EPD_SCK);
    ESP_LOGI(TAG, "  SI0=%d SI1=%d SI2=%d SI3=%d",
             PIN_EPD_D0, PIN_EPD_D1, PIN_EPD_D2, PIN_EPD_D3);
}

void app_main(void)
{
    ESP_LOGI(TAG, "========================================================");
    ESP_LOGI(TAG, "ESP32-P4 + 7.09\" 6-color EPD (NT61522 x2)");
    ESP_LOGI(TAG, "JPEG/PNG decode -> cover-crop -> 6-color dither -> EPD refresh");
    ESP_LOGI(TAG, "reset reason: %d", (int)esp_reset_reason());
    ESP_LOGI(TAG, "idf=%s", esp_get_idf_version());
    ESP_LOGI(TAG, "========================================================");

    log_pin_map();

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    if (nvs_err != ESP_OK) {
        ESP_LOGE(TAG, "nvs init failed: %s", esp_err_to_name(nvs_err));
    }

    if (!storage_msc_start()) {
        ESP_LOGE(TAG, "USB MSC start failed");
        return;
    }

    ESP_LOGI(TAG, "MSC ready: %s exposed as a removable disk.",
             storage_msc_medium() == STORAGE_MEDIUM_SD ? "SD card"
                                                       : "internal 14MB flash");

    transfer_start();
}
