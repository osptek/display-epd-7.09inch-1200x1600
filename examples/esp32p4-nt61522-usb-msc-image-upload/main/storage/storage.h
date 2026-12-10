#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Active MSC medium: the internal "msc" flash partition or an SD card. */
typedef enum {
    STORAGE_MEDIUM_FLASH = 0,
    STORAGE_MEDIUM_SD,
} storage_medium_t;

/* S4: bring up USB high-speed MSC. At boot, probe the SD card first; if a
   usable FAT card is present the MSC medium is the SD card, otherwise the
   internal 14MB "msc" partition. Installs the TinyUSB device driver. */
bool storage_msc_start(void);

/* Switch storage ownership between the USB host and the local app.
   Mounting to APP lets the firmware read/write files at MSC_MOUNT_POINT.
   Switching to APP also makes the host see the medium as removed (eject);
   switching back to USB re-presents it (host re-reads the volume). */
bool storage_msc_mount(bool to_usb);

/* Current active medium. */
storage_medium_t storage_msc_medium(void);

/* Probe the SD slot: initialize the card and check it carries a FAT/FAT32
   filesystem (never formats). Caches the card handle on success. */
bool storage_sd_try_mount(void);

/* Liveness check for the active SD card (CMD13) under the shared SD I/O lock.
   Returns false when the card has been removed / is no longer responding. */
bool storage_sd_alive(void);

/* Runtime medium swap, called from the transfer task when the host is idle:
     - detach USB, delete the current MSC storage
     - create the target medium's storage mounted at APP (/msc)
     - invoke ready(arg) so the caller can re-scan/rebuild its baseline
     - present the storage to USB and reconnect (host re-enumerates)
   Returns true if the requested target is now active (false on rollback). */
bool storage_msc_activate(storage_medium_t target, void (*ready)(void *), void *arg);

/* S5: host write-activity observation (wrapped tud_msc_write10_cb).
   The USB task bumps the counter and timestamp on every host WRITE(10). */
uint32_t storage_msc_write_count(void);
uint32_t storage_msc_last_write_ms(void);

/* While mounted to APP: create a 960000-byte 4bpp test BIN if missing. */
bool storage_write_test_bin_if_missing(const char *path);
