idf_component_register(
    SRCS
        "main.c"
        "epd/epd709.c"
        "storage/storage.c"
        "transfer/transfer.c"
        "image/image_convert.c"
        "image/tjpgd.c"
        "image/stb_image_impl.c"
    INCLUDE_DIRS
        "."
        "bsp"
        "epd"
        "storage"
        "transfer"
        "image"
    REQUIRES
        nvs_flash
        esp_psram
        log
        freertos
        esp_system
        esp_driver_spi
        esp_driver_gpio
        esp_driver_jpeg
        esp_timer
        heap
        fatfs
        wear_levelling
        esp_partition
        esp_driver_sdmmc
        sdmmc
        espressif__esp_tinyusb
        espressif__libpng
        espressif__esp_new_jpeg
        espressif__libjpeg-turbo
)

# Observe host WRITE(10) and the real flash-write completion inside
# esp_tinyusb / wear_levelling, so storage ownership switches only after the
# host's deferred writes have actually drained.
target_link_options(${COMPONENT_LIB} INTERFACE
    "-Wl,--wrap=tud_msc_write10_cb"
    "-Wl,--wrap=tud_msc_read10_cb"
    "-Wl,--wrap=wl_write"
    "-Wl,--wrap=wl_erase_range")
