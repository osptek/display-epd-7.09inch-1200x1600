#pragma once

/* Start the button task:
     - EC11 push (GPIO45) held >= 1.5 s: mount the SD card, display the next
       image (sorted by file name, wraps around), unmount.
     - BOOT (GPIO0) held >= 3 s: full-white refresh. */
void transfer_start(void);
