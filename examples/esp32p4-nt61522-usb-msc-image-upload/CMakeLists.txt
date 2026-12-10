cmake_minimum_required(VERSION 3.16)

set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32p4-epd-7.09-1200x1600-usb-msc-image-upload)

# Re-apply local patches to managed components. `managed_components/` is
# gitignored and is (re)fetched by the component manager, so the source tweaks
# kept under `patches/` must be copied back before compilation. The esp_tinyusb
# MSC patch makes WRITE(10) write through synchronously and guards the medium
# while FAT/WL ownership switches; without it large host copies are corrupted.
set(_msc_managed "${CMAKE_CURRENT_LIST_DIR}/managed_components/espressif__esp_tinyusb")
set(_msc_patches "${CMAKE_CURRENT_LIST_DIR}/patches/espressif__esp_tinyusb")
if(EXISTS "${_msc_managed}/tinyusb_msc.c" AND EXISTS "${_msc_patches}/tinyusb_msc.c")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${_msc_patches}/tinyusb_msc.c"
            "${_msc_managed}/tinyusb_msc.c")
endif()
