/* stb_image implementation unit: JPEG decoding (baseline + progressive) on the
   EPD pipeline's final fallback. Public domain (see stb_image.h). Allocations
   are routed to PSRAM because progressive JPEG needs a large coefficient +
   output buffer. JPEG-only to keep code size/compile time down. */
#include "esp_heap_caps.h"

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#define STBI_NO_THREAD_LOCALS

#define STBI_MALLOC(sz)     heap_caps_malloc(((sz) ? (sz) : 1), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define STBI_REALLOC(p, sz) heap_caps_realloc((p), ((sz) ? (sz) : 1), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define STBI_FREE(p)        heap_caps_free(p)

#include "stb_image.h"
