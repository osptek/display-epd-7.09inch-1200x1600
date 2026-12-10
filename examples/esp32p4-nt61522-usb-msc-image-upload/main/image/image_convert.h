#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Actual image type by content (magic bytes), independent of file extension.
   A file named *.png that actually holds a JPEG is reported as JPEG. */
typedef enum {
    IMAGE_TYPE_UNKNOWN = 0,
    IMAGE_TYPE_JPEG,
    IMAGE_TYPE_PNG,
} image_type_t;

image_type_t image_detect_type(const char *path);

/* S6/S7: decode a JPEG, normalize the long edge to the panel's 1600 axis,
   cover-crop to the native 1200x1600 canvas, Floyd-Steinberg quantize to the
   6-color palette, and pack a 960000-byte 4bpp framebuffer (IC0 480000B then
   IC1 480000B) into `bin`.

   Decoding is hardware-first (ESP32-P4 JPEG codec); if the on-chip engine
   rejects the stream (optimized Huffman tables, unusual segments) it falls back
   to `espressif/esp_new_jpeg` (baseline), then bundled TJpgDec (baseline), then
   stb_image (baseline + progressive, PSRAM). The source file on the MSC is
   never modified. Returns false on any decode/allocation error. */
bool image_jpg_to_epd_bin(const char *src_path, uint8_t *bin, size_t bin_len);

/* Same pipeline for PNG via the official `espressif/libpng` component:
   decode RGBA/RGB/grayscale/palette/16-bit/interlaced PNG, composite alpha
   over white, normalize orientation/cover, dither to the 6-color palette and
   pack the 960000-byte framebuffer. Software decode; buffers in PSRAM. */
bool image_png_to_epd_bin(const char *src_path, uint8_t *bin, size_t bin_len);
