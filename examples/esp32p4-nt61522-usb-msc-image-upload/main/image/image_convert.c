#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/jpeg_decode.h"
#include "esp_jpeg_dec.h"
#include "jpeglib.h"
#include "png.h"
#include "stb_image.h"
#include "tjpgd.h"

#include "image_convert.h"

/* Panel-native framebuffer: 1200x1600, 4bpp, left/right split per IC. */
#define OUT_W 1200
#define OUT_H 1600

static const char *TAG = "imgconv";

/* Chroma gain applied before 6-color quantization (1.0 = off). */
#ifndef VIBRANCE_SAT
#define VIBRANCE_SAT 1.15f
#endif

static uint32_t fnv1a(const uint8_t *p, size_t n)
{
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

typedef struct {
    uint8_t r, g, b;
} rgb_t;

/* NT61522 6-color palette (RGB approximation) and 4bpp codes. */
static const rgb_t PALETTE[6] = {
    {0, 0, 0},       /* black  -> 0x0 */
    {255, 255, 255}, /* white  -> 0x1 */
    {255, 255, 0},   /* yellow -> 0x2 */
    {255, 0, 0},     /* red    -> 0x3 */
    {0, 0, 255},     /* blue   -> 0x5 */
    {0, 255, 0},     /* green  -> 0x6 */
};
static const uint8_t CODES[6] = {0x0, 0x1, 0x2, 0x3, 0x5, 0x6};

static inline uint32_t align16(uint32_t v)
{
    return (v + 15u) & ~15u;
}

static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static void sample_bilinear(const uint8_t *src, uint32_t stride, uint32_t w,
                            uint32_t h, float x, float y, float out[3])
{
    x = clampf(x, 0.0f, (float)(w - 1));
    y = clampf(y, 0.0f, (float)(h - 1));

    uint32_t x0 = (uint32_t)x;
    uint32_t y0 = (uint32_t)y;
    uint32_t x1 = (x0 + 1 < w) ? (x0 + 1) : x0;
    uint32_t y1 = (y0 + 1 < h) ? (y0 + 1) : y0;
    float fx = x - (float)x0;
    float fy = y - (float)y0;

    const uint8_t *p00 = src + (size_t)y0 * stride + (size_t)x0 * 3;
    const uint8_t *p01 = src + (size_t)y0 * stride + (size_t)x1 * 3;
    const uint8_t *p10 = src + (size_t)y1 * stride + (size_t)x0 * 3;
    const uint8_t *p11 = src + (size_t)y1 * stride + (size_t)x1 * 3;

    for (int c = 0; c < 3; c++) {
        float top = p00[c] * (1.0f - fx) + p01[c] * fx;
        float bot = p10[c] * (1.0f - fx) + p11[c] * fx;
        out[c] = top * (1.0f - fy) + bot * fy;
    }
}

static int nearest_palette(float r, float g, float b)
{
    int best = 0;
    float best_d = 1e30f;
    for (int i = 0; i < 6; i++) {
        float dr = r - (float)PALETTE[i].r;
        float dg = g - (float)PALETTE[i].g;
        float db = b - (float)PALETTE[i].b;
        float d = dr * dr + dg * dg + db * db;
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }
    return best;
}

/* Quantize the cover-cropped canvas to palette codes with Floyd-Steinberg.
   codes[] is OUT_W * OUT_H, row-major. */
static void dither_to_codes(const uint8_t *decoded, uint32_t stride,
                            uint32_t sw, uint32_t sh, bool rotate,
                            uint8_t *codes)
{
    uint32_t ew = rotate ? sh : sw;
    uint32_t eh = rotate ? sw : sh;

    float scale_x = (float)OUT_W / (float)ew;
    float scale_y = (float)OUT_H / (float)eh;
    float scale = scale_x > scale_y ? scale_x : scale_y;

    float iw = (float)ew * scale;
    float ih = (float)eh * scale;
    float cx = (iw - (float)OUT_W) * 0.5f;
    float cy = (ih - (float)OUT_H) * 0.5f;

    size_t row_floats = (size_t)3 * (OUT_W + 2);
    float *cur = heap_caps_calloc(row_floats, sizeof(float),
                                  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    float *nxt = heap_caps_calloc(row_floats, sizeof(float),
                                  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (cur == NULL || nxt == NULL) {
        free(cur);
        free(nxt);
        ESP_LOGE(TAG, "dither row buffers alloc failed");
        memset(codes, CODES[1], (size_t)OUT_W * OUT_H); /* white fallback */
        return;
    }

    for (uint32_t oy = 0; oy < OUT_H; oy++) {
        memset(nxt, 0, row_floats * sizeof(float));
        for (uint32_t ox = 0; ox < OUT_W; ox++) {
            size_t ei = (size_t)3 * (ox + 1);

            float u = ((float)ox + cx) / scale;
            float v = ((float)oy + cy) / scale;
            float sx, sy;
            if (rotate) {
                /* 90 deg CCW: rotated(u,v) -> source(sw-1-v, u) */
                sx = (float)(sw - 1) - v;
                sy = u;
            } else {
                sx = u;
                sy = v;
            }

            float rgb[3];
            sample_bilinear(decoded, stride, sw, sh, sx, sy, rgb);

            /* Vibrance: push chroma away from luma before quantization. With
               only 6 inks, mid-tones otherwise dither into lots of white/black
               and photos read washed out. Tunable via VIBRANCE_SAT. */
            float luma = 0.299f * rgb[0] + 0.587f * rgb[1] + 0.114f * rgb[2];
            rgb[0] = clampf(luma + (rgb[0] - luma) * VIBRANCE_SAT, 0.0f, 255.0f);
            rgb[1] = clampf(luma + (rgb[1] - luma) * VIBRANCE_SAT, 0.0f, 255.0f);
            rgb[2] = clampf(luma + (rgb[2] - luma) * VIBRANCE_SAT, 0.0f, 255.0f);

            float r = clampf(rgb[0] + cur[ei], 0.0f, 255.0f);
            float g = clampf(rgb[1] + cur[ei + 1], 0.0f, 255.0f);
            float b = clampf(rgb[2] + cur[ei + 2], 0.0f, 255.0f);

            int bi = nearest_palette(r, g, b);
            codes[(size_t)oy * OUT_W + ox] = CODES[bi];

            float er = r - (float)PALETTE[bi].r;
            float eg = g - (float)PALETTE[bi].g;
            float eb = b - (float)PALETTE[bi].b;

            /* Floyd-Steinberg: 7/16 right, 3/16 down-left, 5/16 down, 1/16 down-right */
            cur[ei + 3] += er * 0.4375f;
            cur[ei + 4] += eg * 0.4375f;
            cur[ei + 5] += eb * 0.4375f;

            nxt[ei - 3] += er * 0.1875f;
            nxt[ei - 2] += eg * 0.1875f;
            nxt[ei - 1] += eb * 0.1875f;

            nxt[ei] += er * 0.3125f;
            nxt[ei + 1] += eg * 0.3125f;
            nxt[ei + 2] += eb * 0.3125f;

            nxt[ei + 3] += er * 0.0625f;
            nxt[ei + 4] += eg * 0.0625f;
            nxt[ei + 5] += eb * 0.0625f;
        }

        float *tmp = cur;
        cur = nxt;
        nxt = tmp;

        if ((oy & 31u) == 0u) {
            vTaskDelay(1); /* yield so the task watchdog stays happy */
        }
    }

    free(cur);
    free(nxt);
}

/* Pack the panel-native 4bpp codes into the two-IC BIN layout:
   IC0 600 columns (480000B) then IC1 600 columns (480000B). */
static bool pack_codes(const uint8_t *codes, uint8_t *bin, size_t bin_len)
{
    const size_t expected = (size_t)OUT_W * OUT_H / 2; /* 960000 */
    if (bin_len < expected) {
        ESP_LOGE(TAG, "bin buffer too small (%u < %u)",
                 (unsigned)bin_len, (unsigned)expected);
        return false;
    }

    uint8_t *out = bin;
    for (int ic = 0; ic < 2; ic++) {
        for (uint32_t y = 0; y < OUT_H; y++) {
            const uint8_t *src = codes + (size_t)y * OUT_W + (size_t)ic * 600;
            for (int bx = 0; bx < 300; bx++) {
                uint8_t hi = src[2 * bx];
                uint8_t lo = src[2 * bx + 1];
                out[bx] = (uint8_t)((hi << 4) | lo);
            }
            out += 300;
        }
        vTaskDelay(1);
    }
    return true;
}

/* Hardware JPEG decode (ESP32-P4 JPEG codec). Returns a PSRAM RGB888 buffer
   padded to a 16-pixel row stride, or NULL if the codec rejects the stream. */
static uint8_t *jpg_decode_hw(const uint8_t *inbuf, uint32_t fsize,
                              uint32_t *out_w, uint32_t *out_h,
                              uint32_t *out_stride)
{
    uint8_t *decoded = NULL;
    jpeg_decoder_handle_t dec = NULL;

    jpeg_decode_picture_info_t info;
    esp_err_t err = jpeg_decoder_get_info(inbuf, fsize, &info);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "jpeg hw header unsupported: %s", esp_err_to_name(err));
        return NULL;
    }
    uint32_t sw = info.width;
    uint32_t sh = info.height;
    if (sw < 2 || sh < 2) {
        ESP_LOGW(TAG, "jpeg hw bad size %ux%u", (unsigned)sw, (unsigned)sh);
        return NULL;
    }

    uint32_t pw = align16(sw);
    uint32_t ph = align16(sh);
    size_t out_bytes = (size_t)pw * ph * 3;

    jpeg_decode_memory_alloc_cfg_t out_cfg = {
        .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER,
    };
    size_t out_alloc = 0;
    decoded = (uint8_t *)jpeg_alloc_decoder_mem(out_bytes, &out_cfg, &out_alloc);
    if (decoded == NULL) {
        ESP_LOGW(TAG, "jpeg hw output alloc failed (%u bytes)", (unsigned)out_bytes);
        return NULL;
    }

    jpeg_decode_engine_cfg_t eng_cfg = {
        .timeout_ms = 2000,
    };
    err = jpeg_new_decoder_engine(&eng_cfg, &dec);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "jpeg hw engine create failed: %s", esp_err_to_name(err));
        free(decoded);
        return NULL;
    }

    jpeg_decode_cfg_t dec_cfg = {
        .output_format = JPEG_DECODE_OUT_FORMAT_RGB888,
        .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_RGB,
        .conv_std = JPEG_YUV_RGB_CONV_STD_BT601,
    };
    uint32_t dec_size = 0;
    int64_t t_decode = esp_timer_get_time();
    err = jpeg_decoder_process(dec, &dec_cfg, (uint8_t *)inbuf, fsize,
                               decoded, (uint32_t)out_alloc, &dec_size);
    jpeg_del_decoder_engine(dec);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "jpeg hw decode failed: %s", esp_err_to_name(err));
        free(decoded);
        return NULL;
    }

    ESP_LOGI(TAG, "decoded %ux%u (hw, padded %ux%u) in %lld ms",
             (unsigned)sw, (unsigned)sh, (unsigned)pw, (unsigned)ph,
             (long long)((esp_timer_get_time() - t_decode) / 1000));
    *out_w = sw;
    *out_h = sh;
    *out_stride = pw * 3;
    return decoded;
}

/* Software JPEG decode fallback via `espressif/esp_new_jpeg` (baseline JPEG).
   Used when the hardware codec rejects a stream (e.g. baseline SOF0/4:2:0
   that the P4 engine refuses). Returns a PSRAM RGB888 buffer or NULL. */
static uint8_t *jpg_decode_sw(const uint8_t *inbuf, uint32_t fsize,
                              uint32_t *out_w, uint32_t *out_h,
                              uint32_t *out_stride)
{
    jpeg_dec_config_t cfg = DEFAULT_JPEG_DEC_CONFIG();
    cfg.output_type = JPEG_PIXEL_FORMAT_RGB888;
    cfg.rotate = JPEG_ROTATE_0D;
    cfg.scale.width = 0;
    cfg.scale.height = 0;
    cfg.clipper.width = 0;
    cfg.clipper.height = 0;
    cfg.block_enable = false;

    jpeg_dec_handle_t hd = NULL;
    jpeg_error_t err = jpeg_dec_open(&cfg, &hd);
    if (err != JPEG_ERR_OK || hd == NULL) {
        ESP_LOGE(TAG, "jpeg sw open failed: %d", (int)err);
        return NULL;
    }

    jpeg_dec_io_t io;
    memset(&io, 0, sizeof(io));
    io.inbuf = (uint8_t *)inbuf;
    io.inbuf_len = (int)fsize;

    jpeg_dec_header_info_t info;
    err = jpeg_dec_parse_header(hd, &io, &info);
    if (err != JPEG_ERR_OK) {
        ESP_LOGE(TAG, "jpeg sw header failed: %d", (int)err);
        jpeg_dec_close(hd);
        return NULL;
    }
    uint32_t sw = info.width;
    uint32_t sh = info.height;
    if (sw < 2 || sh < 2) {
        ESP_LOGE(TAG, "jpeg sw bad size %ux%u", (unsigned)sw, (unsigned)sh);
        jpeg_dec_close(hd);
        return NULL;
    }

    int out_len = 0;
    err = jpeg_dec_get_outbuf_len(hd, &out_len);
    if (err != JPEG_ERR_OK || out_len <= 0) {
        ESP_LOGE(TAG, "jpeg sw outbuf len failed: %d", (int)err);
        jpeg_dec_close(hd);
        return NULL;
    }

    uint8_t *decoded = (uint8_t *)heap_caps_aligned_alloc(
        16, (size_t)out_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (decoded == NULL) {
        ESP_LOGE(TAG, "jpeg sw output alloc failed (%d bytes)", out_len);
        jpeg_dec_close(hd);
        return NULL;
    }
    io.outbuf = decoded;
    io.out_size = out_len;

    int64_t t_decode = esp_timer_get_time();
    err = jpeg_dec_process(hd, &io);
    jpeg_dec_close(hd);
    if (err != JPEG_ERR_OK) {
        ESP_LOGE(TAG, "jpeg sw decode failed: %d", (int)err);
        free(decoded);
        return NULL;
    }

    ESP_LOGI(TAG, "decoded %ux%u (sw) in %lld ms",
             (unsigned)sw, (unsigned)sh,
             (long long)((esp_timer_get_time() - t_decode) / 1000));
    *out_w = sw;
    *out_h = sh;
    *out_stride = sw * 3;
    return decoded;
}

/* Software JPEG decode fallback #2 via TJpgDec (ChaN R0.03). Handles baseline
   JPEGs that the P4 HW engine and esp_new_jpeg reject (e.g. optimized Huffman
   tables / no APP1). Outputs RGB888 into a PSRAM buffer (tjpgd emits BGR, we
   swap to RGB to match the sampler). */
typedef struct {
    const uint8_t *data;
    size_t size;
    size_t pos;
    uint8_t *dst;
    uint32_t dst_w;
} tjpgd_ctx_t;

static size_t tjpgd_in(JDEC *jd, uint8_t *buf, size_t n)
{
    tjpgd_ctx_t *c = (tjpgd_ctx_t *)jd->device;
    if (n == 0) {
        return 0;
    }
    size_t remain = c->size - c->pos;
    if (n > remain) {
        n = remain;
    }
    if (buf != NULL) {
        memcpy(buf, c->data + c->pos, n);
    }
    c->pos += n;
    return n;
}

static int tjpgd_out(JDEC *jd, void *bitmap, JRECT *rect)
{
    tjpgd_ctx_t *c = (tjpgd_ctx_t *)jd->device;
    const uint8_t *src = (const uint8_t *)bitmap; /* B,G,R order */
    int w = (int)rect->right - (int)rect->left + 1;
    int h = (int)rect->bottom - (int)rect->top + 1;
    for (int y = 0; y < h; y++) {
        uint8_t *drow = c->dst + (size_t)(rect->top + y) * c->dst_w * 3 +
                        (size_t)rect->left * 3;
        const uint8_t *srow = src + (size_t)y * w * 3;
        for (int x = 0; x < w; x++) {
            drow[x * 3 + 0] = srow[x * 3 + 2]; /* R */
            drow[x * 3 + 1] = srow[x * 3 + 1]; /* G */
            drow[x * 3 + 2] = srow[x * 3 + 0]; /* B */
        }
    }
    return 1;
}

static uint8_t *jpg_decode_tjpgd(const uint8_t *inbuf, uint32_t fsize,
                                 uint32_t *out_w, uint32_t *out_h,
                                 uint32_t *out_stride)
{
    const size_t pool_size = 24 * 1024;
    void *pool = heap_caps_malloc(pool_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (pool == NULL) {
        ESP_LOGE(TAG, "tjpgd pool alloc failed");
        return NULL;
    }

    JDEC jd;
    tjpgd_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.data = inbuf;
    ctx.size = fsize;

    JRESULT r = jd_prepare(&jd, tjpgd_in, pool, pool_size, &ctx);
    if (r != JDR_OK) {
        ESP_LOGW(TAG, "tjpgd prepare failed: %d", (int)r);
        free(pool);
        return NULL;
    }
    uint32_t w = jd.width;
    uint32_t h = jd.height;
    if (w < 2 || h < 2) {
        ESP_LOGW(TAG, "tjpgd bad size %ux%u", (unsigned)w, (unsigned)h);
        free(pool);
        return NULL;
    }

    uint8_t *dst = (uint8_t *)heap_caps_malloc((size_t)w * h * 3,
                                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (dst == NULL) {
        ESP_LOGE(TAG, "tjpgd output alloc failed (%u bytes)", (unsigned)(w * h * 3));
        free(pool);
        return NULL;
    }
    ctx.dst = dst;
    ctx.dst_w = w;

    int64_t t = esp_timer_get_time();
    r = jd_decomp(&jd, tjpgd_out, 0);
    free(pool);
    if (r != JDR_OK) {
        ESP_LOGW(TAG, "tjpgd decomp failed: %d", (int)r);
        free(dst);
        return NULL;
    }

    ESP_LOGI(TAG, "decoded %ux%u (tjpgd) in %lld ms",
             (unsigned)w, (unsigned)h,
             (long long)((esp_timer_get_time() - t) / 1000));
    *out_w = w;
    *out_h = h;
    *out_stride = w * 3;
    return dst;
}

/* Final software fallback via stb_image (public domain, single header). Handles
   baseline AND progressive JPEG (SOF2) that the P4 HW engine, esp_new_jpeg and
   TJpgDec all reject. Decodes to RGB888 in PSRAM. */
static uint8_t *jpg_decode_stb(const uint8_t *inbuf, uint32_t fsize,
                               uint32_t *out_w, uint32_t *out_h,
                               uint32_t *out_stride)
{
    int w = 0, h = 0, n = 0;
    int64_t t = esp_timer_get_time();
    unsigned char *px = stbi_load_from_memory(inbuf, (int)fsize, &w, &h, &n, 3);
    if (px == NULL) {
        ESP_LOGW(TAG, "stb_image decode failed: %s", stbi_failure_reason());
        return NULL;
    }
    if (w < 2 || h < 2) {
        ESP_LOGW(TAG, "stb_image bad size %dx%d", w, h);
        stbi_image_free(px);
        return NULL;
    }
    ESP_LOGI(TAG, "decoded %dx%d (stb, %d comp) in %lld ms", w, h, n,
             (long long)((esp_timer_get_time() - t) / 1000));
    *out_w = (uint32_t)w;
    *out_h = (uint32_t)h;
    *out_stride = (uint32_t)w * 3;
    return (uint8_t *)px;
}

/* Ultimate software fallback via libjpeg-turbo (espressif/libjpeg-turbo). It is
   the only decoder here that handles arithmetic-coded streams (SOF9/10/11) and
   lossless JPEG (SOF3/11); stb_image/hw/esp_new_jpeg/TJpgDec cannot. Decodes to
   RGB888 in PSRAM (component's memory manager prefers PSRAM). Uses the classic
   libjpeg API with a longjmp error handler, as the library aborts via error_exit. */
typedef struct {
    struct jpeg_error_mgr pub;
    jmp_buf jmp;
} lj_err_t;

static void lj_error_exit(j_common_ptr cinfo)
{
    lj_err_t *e = (lj_err_t *)cinfo->err;
    char msg[JMSG_LENGTH_MAX];
    (*cinfo->err->format_message)(cinfo, msg);
    ESP_LOGW(TAG, "libjpeg: %s", msg);
    longjmp(e->jmp, 1);
}

/* Target decode size: fully cover the panel after rotation (1200x1600), i.e.
   long edge >= 1600 and short edge >= 1200, so the cover step never upscales.
   libjpeg-turbo can only scale by N/8 (DCT scaling), so pick the smallest N/8
   that still covers, capped by available PSRAM. */
#define DECODE_TARGET_LONG  1600u
#define DECODE_TARGET_SHORT 1200u

static unsigned lj_pick_scale(unsigned w, unsigned h)
{
    if (w < 2 || h < 2) {
        return 8;
    }

    unsigned need = 8;
    for (unsigned n = 1; n <= 8; n++) {
        uint64_t sw = ((uint64_t)w * n + 7) / 8;
        uint64_t sh = ((uint64_t)h * n + 7) / 8;
        uint64_t sl = (sw > sh) ? sw : sh;
        uint64_t ss = (sw > sh) ? sh : sw;
        if (sl >= DECODE_TARGET_LONG && ss >= DECODE_TARGET_SHORT) {
            need = n;
            break;
        }
    }

    /* If even that would not fit in PSRAM, downscale further (accept a mild
       upscale in the cover step) rather than failing on allocation. */
    size_t freeb = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    size_t cap = (freeb > (4u << 20)) ? (freeb - (4u << 20)) : (freeb / 2);
    while (need > 1) {
        uint64_t sw = ((uint64_t)w * need + 7) / 8;
        uint64_t sh = ((uint64_t)h * need + 7) / 8;
        if (sw * sh * 3 <= cap) {
            break;
        }
        need--;
    }
    return need;
}

static uint8_t *jpg_decode_libjpeg(const uint8_t *inbuf, uint32_t fsize, bool allow_scale,
                                   uint32_t *out_w, uint32_t *out_h,
                                   uint32_t *out_stride)
{
    struct jpeg_decompress_struct cinfo;
    lj_err_t jerr;
    volatile bool created = false;
    uint8_t *volatile dst = NULL;

    memset(&cinfo, 0, sizeof(cinfo));
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = lj_error_exit;

    if (setjmp(jerr.jmp)) {
        if (created) {
            jpeg_destroy_decompress(&cinfo);
        }
        free(dst);
        return NULL;
    }

    jpeg_create_decompress(&cinfo);
    created = true;
    jpeg_mem_src(&cinfo, (unsigned char *)inbuf, (unsigned long)fsize);
    jpeg_read_header(&cinfo, TRUE);

    cinfo.out_color_space = JCS_RGB;
    if (allow_scale) {
        unsigned n = lj_pick_scale(cinfo.image_width, cinfo.image_height);
        if (n < 8) {
            cinfo.scale_num = n;
            cinfo.scale_denom = 8;
        }
    }
    jpeg_start_decompress(&cinfo);

    uint32_t w = cinfo.output_width;
    uint32_t h = cinfo.output_height;
    if (w < 2 || h < 2) {
        ESP_LOGW(TAG, "libjpeg bad size %ux%u", (unsigned)w, (unsigned)h);
        jpeg_destroy_decompress(&cinfo);
        return NULL;
    }

    size_t stride = (size_t)w * 3;
    int64_t t = esp_timer_get_time();
    dst = (uint8_t *)heap_caps_aligned_alloc(16, stride * h,
                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (dst == NULL) {
        ESP_LOGE(TAG, "libjpeg output alloc failed (%u bytes)",
                 (unsigned)(stride * h));
        jpeg_destroy_decompress(&cinfo);
        return NULL;
    }

    while (cinfo.output_scanline < cinfo.output_height) {
        JSAMPROW row = dst + (size_t)cinfo.output_scanline * stride;
        jpeg_read_scanlines(&cinfo, &row, 1);
    }

    jpeg_finish_decompress(&cinfo);
    jpeg_destroy_decompress(&cinfo);

    ESP_LOGI(TAG, "decoded %ux%u (libjpeg-turbo) in %lld ms",
             (unsigned)w, (unsigned)h,
             (long long)((esp_timer_get_time() - t) / 1000));
    *out_w = w;
    *out_h = h;
    *out_stride = (uint32_t)stride;
    return (uint8_t *)dst;
}

/* P0: JPEG coding-mode detection. Scans the marker segments up to the first SOS
   to find the frame header (SOFn) plus DHP, then classifies the stream. This is
   purely informational/routing: it lets us log the mode and send progressive
   (SOF2) straight to stb_image instead of tripping the baseline-only decoders. */
typedef struct {
    uint8_t sof;      /* SOF marker byte (0xC0..0xCF), 0 if none found */
    bool progressive; /* SOF2 / SOF10 */
    bool lossless;    /* SOF3 / SOF11 */
    bool hierarchical;/* DHP present, or differential SOF5/6/7/13/14/15 */
    bool arithmetic;  /* arithmetic-coded SOF9/10/11/13/14/15 */
    uint16_t width;   /* frame width from SOF, 0 if unknown */
    uint16_t height;  /* frame height from SOF, 0 if unknown */
    const char *mode;
    const char *entropy;
} jpg_mode_t;

static bool is_sof_marker(uint8_t m)
{
    switch (m) {
    case 0xC0: case 0xC1: case 0xC2: case 0xC3:
    case 0xC5: case 0xC6: case 0xC7:
    case 0xC9: case 0xCA: case 0xCB:
    case 0xCD: case 0xCE: case 0xCF:
        return true;
    default:
        return false;
    }
}

static void jpg_probe_mode(const uint8_t *d, size_t n, jpg_mode_t *out)
{
    memset(out, 0, sizeof(*out));
    out->mode = "unknown";
    out->entropy = "unknown";

    if (n < 4 || d[0] != 0xFF || d[1] != 0xD8) {
        return; /* missing SOI */
    }

    size_t i = 2;
    uint8_t sof = 0;
    bool dhp = false;

    while (i + 1 < n) {
        if (d[i] != 0xFF) {
            i++;
            continue;
        }
        uint8_t m = d[i + 1];
        if (m == 0xFF) { /* fill byte before a marker */
            i++;
            continue;
        }
        if (m == 0x00) { /* invalid before SOS */
            i += 2;
            continue;
        }
        if (m == 0x01 || (m >= 0xD0 && m <= 0xD9)) { /* TEM/RST/SOI/EOI */
            i += 2;
            continue;
        }
        if (m == 0xDA) { /* SOS: frame header already seen */
            break;
        }
        if (i + 3 >= n) {
            break;
        }
        uint16_t len = (uint16_t)((d[i + 2] << 8) | d[i + 3]);
        if (len < 2) {
            break;
        }
        if (m == 0xDE) { /* DHP -> hierarchical */
            dhp = true;
        }
        if (sof == 0 && is_sof_marker(m)) {
            sof = m;
            /* SOF payload: len(2) precision(1) height(2) width(2) ... */
            if (len >= 7 && i + 9 <= n) {
                out->height = (uint16_t)((d[i + 5] << 8) | d[i + 6]);
                out->width = (uint16_t)((d[i + 7] << 8) | d[i + 8]);
            }
        }
        i += 2u + len;
    }

    out->sof = sof;
    out->hierarchical = dhp ||
        (sof == 0xC5 || sof == 0xC6 || sof == 0xC7 ||
         sof == 0xCD || sof == 0xCE || sof == 0xCF);
    out->arithmetic = (sof == 0xC9 || sof == 0xCA || sof == 0xCB ||
                       sof == 0xCD || sof == 0xCE || sof == 0xCF);
    out->progressive = (sof == 0xC2 || sof == 0xCA);
    out->lossless = (sof == 0xC3 || sof == 0xCB);
    out->entropy = sof ? (out->arithmetic ? "arithmetic" : "huffman") : "unknown";

    switch (sof) {
    case 0xC0: out->mode = "baseline(SOF0)"; break;
    case 0xC1: out->mode = "extended-sequential(SOF1)"; break;
    case 0xC2: out->mode = "progressive(SOF2)"; break;
    case 0xC3: out->mode = "lossless(SOF3)"; break;
    case 0xC5: out->mode = "diff-sequential(SOF5)"; break;
    case 0xC6: out->mode = "diff-progressive(SOF6)"; break;
    case 0xC7: out->mode = "diff-lossless(SOF7)"; break;
    case 0xC9: out->mode = "extended-sequential(SOF9,arith)"; break;
    case 0xCA: out->mode = "progressive(SOF10,arith)"; break;
    case 0xCB: out->mode = "lossless(SOF11,arith)"; break;
    case 0xCD: out->mode = "diff-sequential(SOF13,arith)"; break;
    case 0xCE: out->mode = "diff-progressive(SOF14,arith)"; break;
    case 0xCF: out->mode = "diff-lossless(SOF15,arith)"; break;
    default:   out->mode = "unknown"; break;
    }
}

image_type_t image_detect_type(const char *path)
{
    if (path == NULL) {
        return IMAGE_TYPE_UNKNOWN;
    }
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        return IMAGE_TYPE_UNKNOWN;
    }
    uint8_t sig[8];
    size_t n = fread(sig, 1, sizeof(sig), f);
    fclose(f);

    if (n >= 8 && sig[0] == 0x89 && sig[1] == 0x50 && sig[2] == 0x4E && sig[3] == 0x47 &&
        sig[4] == 0x0D && sig[5] == 0x0A && sig[6] == 0x1A && sig[7] == 0x0A) {
        return IMAGE_TYPE_PNG;
    }
    if (n >= 3 && sig[0] == 0xFF && sig[1] == 0xD8 && sig[2] == 0xFF) {
        return IMAGE_TYPE_JPEG;
    }
    return IMAGE_TYPE_UNKNOWN;
}

bool image_jpg_to_epd_bin(const char *src_path, uint8_t *bin, size_t bin_len)
{
    if (src_path == NULL || bin == NULL) {
        return false;
    }

    bool ok = false;
    FILE *f = NULL;
    uint8_t *inbuf = NULL;
    uint8_t *decoded = NULL;
    uint8_t *codes = NULL;
    uint32_t sw = 0;
    uint32_t sh = 0;
    uint32_t stride = 0;
    int64_t t_start = esp_timer_get_time();

    f = fopen(src_path, "rb");
    if (f == NULL) {
        ESP_LOGE(TAG, "open %s failed", src_path);
        goto cleanup;
    }
    if (fseek(f, 0, SEEK_END) != 0) {
        goto cleanup;
    }
    long fsize = ftell(f);
    if (fsize <= 0) {
        ESP_LOGE(TAG, "bad file size %ld", fsize);
        goto cleanup;
    }
    if (fseek(f, 0, SEEK_SET) != 0) {
        goto cleanup;
    }

    inbuf = (uint8_t *)heap_caps_malloc((size_t)fsize,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (inbuf == NULL) {
        ESP_LOGE(TAG, "input buffer alloc failed (%ld)", fsize);
        goto cleanup;
    }
    if (fread(inbuf, 1, (size_t)fsize, f) != (size_t)fsize) {
        ESP_LOGE(TAG, "read %s failed", src_path);
        goto cleanup;
    }
    ESP_LOGI(TAG, "JPG read %ld bytes fnv=0x%08x", fsize,
             (unsigned)fnv1a(inbuf, (size_t)fsize));
    fclose(f);
    f = NULL;

    /* P0: detect coding mode and log it, making coverage gaps explicit. */
    jpg_mode_t mode;
    jpg_probe_mode(inbuf, (size_t)fsize, &mode);
    ESP_LOGI(TAG, "JPG mode: %s, entropy=%s", mode.mode, mode.entropy);
    if (mode.sof == 0) {
        ESP_LOGW(TAG, "JPG: no SOF marker (invalid/truncated header)");
    } else if (mode.hierarchical) {
        ESP_LOGW(TAG, "JPG: hierarchical (DHP/differential SOF) unsupported");
    } else if (mode.arithmetic || mode.lossless) {
        ESP_LOGI(TAG, "JPG: %s -> libjpeg-turbo", mode.mode);
    }

    /* Routing:
       - arithmetic (SOF9/10/11) / lossless (SOF3/11): only libjpeg-turbo can
         decode these, so go straight there;
       - large frames (>4 MP): libjpeg-turbo with N/8 scaling first, so a full
         resolution RGB buffer would not exhaust PSRAM;
       - progressive Huffman (SOF2): stb_image first;
       - everything else: HW (fast) -> esp_new_jpeg -> TJpgDec -> stb, with
         libjpeg-turbo as the final catch-all. */
    bool allow_scale = !mode.lossless;
    bool big = (mode.width && mode.height &&
                (uint64_t)mode.width * mode.height > 4000000ULL);
    bool lj_tried = false;
    if (mode.arithmetic || mode.lossless) {
        ESP_LOGI(TAG, "routing to libjpeg-turbo (arith/lossless)");
        decoded = jpg_decode_libjpeg(inbuf, (uint32_t)fsize, allow_scale, &sw, &sh, &stride);
        lj_tried = true;
    }
    if (decoded == NULL && big && !mode.lossless) {
        ESP_LOGI(TAG, "large JPEG %ux%u: routing to scaled libjpeg-turbo",
                 (unsigned)mode.width, (unsigned)mode.height);
        decoded = jpg_decode_libjpeg(inbuf, (uint32_t)fsize, true, &sw, &sh, &stride);
        lj_tried = true;
    }
    bool stb_tried = false;
    if (decoded == NULL && mode.progressive && !mode.arithmetic) {
        ESP_LOGI(TAG, "progressive JPEG: routing to stb_image");
        decoded = jpg_decode_stb(inbuf, (uint32_t)fsize, &sw, &sh, &stride);
        stb_tried = true;
    }
    if (decoded == NULL) {
        decoded = jpg_decode_hw(inbuf, (uint32_t)fsize, &sw, &sh, &stride);
    }
    if (decoded == NULL) {
        ESP_LOGW(TAG, "hardware JPEG decoder unavailable; trying esp_new_jpeg");
        decoded = jpg_decode_sw(inbuf, (uint32_t)fsize, &sw, &sh, &stride);
    }
    if (decoded == NULL) {
        ESP_LOGW(TAG, "esp_new_jpeg failed; trying tjpgd");
        decoded = jpg_decode_tjpgd(inbuf, (uint32_t)fsize, &sw, &sh, &stride);
    }
    if (decoded == NULL && !stb_tried && !mode.arithmetic && !mode.lossless) {
        ESP_LOGW(TAG, "tjpgd failed; trying stb_image (baseline/progressive)");
        decoded = jpg_decode_stb(inbuf, (uint32_t)fsize, &sw, &sh, &stride);
    }
    if (decoded == NULL && !lj_tried) {
        ESP_LOGW(TAG, "trying libjpeg-turbo (final fallback)");
        decoded = jpg_decode_libjpeg(inbuf, (uint32_t)fsize, allow_scale, &sw, &sh, &stride);
    }
    if (decoded == NULL) {
        if (mode.progressive && (uint64_t)mode.width * mode.height > 4000000ULL) {
            ESP_LOGE(TAG, "JPEG decode failed: %ux%u progressive needs ~%u MB for "
                     "full-image coefficients, exceeds free PSRAM (%u KB). Resize "
                     "smaller or re-save as baseline/standard JPEG.",
                     (unsigned)mode.width, (unsigned)mode.height,
                     (unsigned)(((uint64_t)mode.width * mode.height * 3) >> 20),
                     (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) >> 10));
        } else {
            ESP_LOGE(TAG, "JPEG decode failed (hw, sw, tjpgd, stb, libjpeg) for %s",
                     src_path);
        }
        goto cleanup;
    }

    codes = (uint8_t *)heap_caps_malloc((size_t)OUT_W * OUT_H,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (codes == NULL) {
        ESP_LOGE(TAG, "codes buffer alloc failed");
        goto cleanup;
    }

    bool rotate = (sw >= sh); /* landscape -> 90 deg CCW so long edge is vertical */
    int64_t t_dither = esp_timer_get_time();
    dither_to_codes(decoded, stride, sw, sh, rotate, codes);
    ESP_LOGI(TAG, "rotate=%d, dithered %dx%d in %lld ms", rotate, OUT_W, OUT_H,
             (long long)((esp_timer_get_time() - t_dither) / 1000));

    const size_t expected = (size_t)OUT_W * OUT_H / 2; /* 960000 */
    int64_t t_pack = esp_timer_get_time();
    if (!pack_codes(codes, bin, bin_len)) {
        goto cleanup;
    }
    ESP_LOGI(TAG, "packed %u bytes in %lld ms", (unsigned)expected,
             (long long)((esp_timer_get_time() - t_pack) / 1000));

    ESP_LOGI(TAG, "JPG -> EPD BIN total %lld ms",
             (long long)((esp_timer_get_time() - t_start) / 1000));
    ok = true;

cleanup:
    if (f != NULL) {
        fclose(f);
    }
    free(codes);
    free(decoded);
    free(inbuf);
    return ok;
}

bool image_png_to_epd_bin(const char *src_path, uint8_t *bin, size_t bin_len)
{
    if (src_path == NULL || bin == NULL) {
        return false;
    }

    bool ok = false;
    FILE *f = NULL;
    uint8_t *inbuf = NULL;
    uint8_t *decoded = NULL;
    uint8_t *codes = NULL;
    png_image image;
    memset(&image, 0, sizeof(image));
    image.version = PNG_IMAGE_VERSION;
    bool image_open = false;
    int64_t t_start = esp_timer_get_time();

    f = fopen(src_path, "rb");
    if (f == NULL) {
        ESP_LOGE(TAG, "open %s failed", src_path);
        goto cleanup;
    }
    if (fseek(f, 0, SEEK_END) != 0) {
        goto cleanup;
    }
    long fsize = ftell(f);
    if (fsize <= 0) {
        ESP_LOGE(TAG, "bad file size %ld", fsize);
        goto cleanup;
    }
    if (fseek(f, 0, SEEK_SET) != 0) {
        goto cleanup;
    }

    inbuf = (uint8_t *)heap_caps_malloc((size_t)fsize,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (inbuf == NULL) {
        ESP_LOGE(TAG, "input buffer alloc failed (%ld)", fsize);
        goto cleanup;
    }
    if (fread(inbuf, 1, (size_t)fsize, f) != (size_t)fsize) {
        ESP_LOGE(TAG, "read %s failed", src_path);
        goto cleanup;
    }
    ESP_LOGI(TAG, "PNG read %ld bytes fnv=0x%08x", fsize,
             (unsigned)fnv1a(inbuf, (size_t)fsize));
    fclose(f);
    f = NULL;

    /* The simplified API accepts every PNG flavor and converts to RGB,
       compositing any alpha over the white background below. */
    if (!png_image_begin_read_from_memory(&image, inbuf, (size_t)fsize)) {
        ESP_LOGE(TAG, "png header parse failed: %s", image.message);
        goto cleanup;
    }
    image_open = true;

    uint32_t sw = image.width;
    uint32_t sh = image.height;
    if (sw < 2 || sh < 2) {
        ESP_LOGE(TAG, "bad png size %ux%u", (unsigned)sw, (unsigned)sh);
        goto cleanup;
    }

    /* libpng's simplified API cannot downscale; a full RGB buffer must fit in
       PSRAM. Reject oversized PNGs with a clear message instead of failing on
       allocation. (JPEG has DCT scaling; PNG would need row-sampling.) */
    size_t need_rgb = (size_t)sw * sh * 3;
    size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    size_t reserve = 3u << 20;
    size_t cap = (free_psram > reserve) ? (free_psram - reserve) : (free_psram / 2);
    if (need_rgb > cap) {
        ESP_LOGE(TAG, "PNG too large: %ux%u needs ~%u MB RGB but only ~%u MB PSRAM "
                 "available; please resize (e.g. <= %u MP) or convert",
                 (unsigned)sw, (unsigned)sh, (unsigned)(need_rgb >> 20),
                 (unsigned)(cap >> 20), (unsigned)(cap / 3 / 1000000));
        goto cleanup;
    }

    image.format = PNG_FORMAT_RGB;
    size_t out_bytes = PNG_IMAGE_SIZE(image);
    decoded = (uint8_t *)heap_caps_malloc(out_bytes,
                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (decoded == NULL) {
        ESP_LOGE(TAG, "output buffer alloc failed (%u bytes)", (unsigned)out_bytes);
        goto cleanup;
    }

    png_color background = {255, 255, 255};
    int64_t t_decode = esp_timer_get_time();
    if (!png_image_finish_read(&image, &background, decoded, 0, NULL)) {
        ESP_LOGE(TAG, "png decode failed: %s", image.message);
        goto cleanup;
    }
    image_open = false; /* finish_read released the png_image */
    ESP_LOGI(TAG, "decoded %ux%u in %lld ms",
             (unsigned)sw, (unsigned)sh,
             (long long)((esp_timer_get_time() - t_decode) / 1000));

    codes = (uint8_t *)heap_caps_malloc((size_t)OUT_W * OUT_H,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (codes == NULL) {
        ESP_LOGE(TAG, "codes buffer alloc failed");
        goto cleanup;
    }

    bool rotate = (sw >= sh); /* landscape -> 90 deg CCW so long edge is vertical */
    int64_t t_dither = esp_timer_get_time();
    dither_to_codes(decoded, sw * 3, sw, sh, rotate, codes);
    ESP_LOGI(TAG, "rotate=%d, dithered %dx%d in %lld ms", rotate, OUT_W, OUT_H,
             (long long)((esp_timer_get_time() - t_dither) / 1000));

    const size_t expected = (size_t)OUT_W * OUT_H / 2; /* 960000 */
    int64_t t_pack = esp_timer_get_time();
    if (!pack_codes(codes, bin, bin_len)) {
        goto cleanup;
    }
    ESP_LOGI(TAG, "packed %u bytes in %lld ms", (unsigned)expected,
             (long long)((esp_timer_get_time() - t_pack) / 1000));

    ESP_LOGI(TAG, "PNG -> EPD BIN total %lld ms",
             (long long)((esp_timer_get_time() - t_start) / 1000));
    ok = true;

cleanup:
    if (f != NULL) {
        fclose(f);
    }
    if (image_open) {
        png_image_free(&image);
    }
    free(codes);
    free(decoded);
    free(inbuf);
    return ok;
}
