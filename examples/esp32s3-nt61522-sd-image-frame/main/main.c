/*
 * SPDX-FileCopyrightText: Copyright 2026 OSPTEK
 * SPDX-License-Identifier: CC-BY-4.0
 *
 * https://github.com/osptek
 */

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"

#include "board_pins.h"
#include "transfer.h"

static const char *TAG = "epd709-app";

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3 + 7.09\" 6-color EPD (NT61522 x2) SD image frame");
    ESP_LOGI(TAG, "reset reason: %d, idf=%s", (int)esp_reset_reason(), esp_get_idf_version());
    ESP_LOGI(TAG, "EPD: RST=%d BUSY=%d DC=%d CSM=%d CSS=%d SCL=%d SI0=%d",
             PIN_EPD_RST, PIN_EPD_BUSY, PIN_EPD_DC, PIN_EPD_CS0, PIN_EPD_CS1,
             PIN_EPD_SCK, PIN_EPD_D0);

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    if (nvs_err != ESP_OK) {
        ESP_LOGE(TAG, "nvs init failed: %s", esp_err_to_name(nvs_err));
    }

    transfer_start();
    ESP_LOGI(TAG, "ready: hold EC11 push (GPIO%d) to show the next SD image", PIN_EC11_PUSH);
}
