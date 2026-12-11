#pragma once

#include <stdbool.h>

/* Mount the FAT/FAT32 volume of the SD card (SDMMC, 4-bit) at SD_MOUNT_POINT.
   Never formats the card. Returns false when no usable card is present. */
bool storage_sd_mount(void);

/* Unmount and release the SD host so the card can be swapped safely. */
void storage_sd_unmount(void);
