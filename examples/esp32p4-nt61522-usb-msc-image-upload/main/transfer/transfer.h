#pragma once

/* S5: monitor host write activity on the MSC volume. After the host has been
   idle for a moment, eject the medium (mount to APP), pick the newest image,
   then re-present the volume to the host.

   Decode/convert/display are added in later stages; this module currently
   performs the transfer-complete detection and selection plumbing. */
void transfer_start(void);
