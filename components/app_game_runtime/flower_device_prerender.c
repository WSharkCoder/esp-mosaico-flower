// SPDX-License-Identifier: Apache-2.0
/* Device-only hardware JPEG decoder for the prerecorded frames:
 *   - prerender_v11.bin: show..reveal, 81 480x480 4:4:4 JPEGs
 *   - prerender_scatter_v11.bin: shake2 scatter, 46 frames
 * Both FLPR containers live in the external flower_res data partition (see
 * tools/build_data_partition.py). The partition is memory-mapped (see
 * flower_device_data.c), so the first 1 KiB header/offset/size table of each
 * segment and every frame's JPEG bits are read directly from the mapping. Each
 * frame is decoded RGB565 directly from the mapped flash pointer when the JPEG
 * engine accepts it, otherwise copied into a lazily allocated PSRAM input
 * buffer and retried; the working input strategy is remembered. Frames decode
 * directly into the Engine framebuffer when its alignment allows, otherwise
 * into a lazily allocated PSRAM scratch buffer followed by a PIE RGB565 copy.
 * Every failure returns false so the live compositor can draw. On device the
 * fast renderer is always installed when prerender/fast init succeed; the
 * slow render_scene fallback is Host-verified only and cannot resolve the
 * frames cropped out of the device atlases. */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "private/flower_device_prerender.h"
#include "private/flower_device_data.h"
#include "include/flower_frame_source.h"
#include "raylib_lite_rgb565.h"
#include "driver/jpeg_decode.h"
#include "driver/jpeg_types.h"
#include "esp_cache.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#define PRERENDER_LOG_TAG "flower"
#define PRERENDER_SHOW_ASSET_NAME "prerender_v11.bin"
#define PRERENDER_SCATTER_ASSET_NAME "prerender_scatter_v11.bin"
#define PRERENDER_MAGIC 0x52504C46u /* "FLPR" */
#define PRERENDER_VERSION 1u
#define PRERENDER_HEADER_SIZE 1024u
#define PRERENDER_SHOW_FRAMES 81u
#define PRERENDER_SCATTER_FRAMES 46u
#define PRERENDER_TOTAL_FRAMES (PRERENDER_SHOW_FRAMES + PRERENDER_SCATTER_FRAMES)
#define PRERENDER_WIDTH 480u
#define PRERENDER_HEIGHT 480u
#define PRERENDER_FRAME_BYTES (PRERENDER_WIDTH * PRERENDER_HEIGHT * 2u)
#define PRERENDER_OFFSETS_OFFSET 48u
#define PRERENDER_JPEG_TIMEOUT_MS 100

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t header_size;
    uint16_t frame_count;
    uint16_t width;
    uint16_t height;
    uint16_t quality;
    uint16_t subsampling;
    uint16_t flags;
    uint32_t payload_bytes;
    uint32_t total_bytes;
    uint32_t max_frame_bytes;
    uint32_t min_frame_bytes;
    uint8_t reserved[12];
} pr_header_t;

typedef struct {
    const char *asset_name;
    const uint8_t *table;
    const uint8_t *map_base;
    uint8_t table_copy[PRERENDER_HEADER_SIZE];
    uint32_t entry_size;
    uint32_t total_bytes;
    uint32_t frame_count;
    uint32_t offsets_off;
    uint32_t sizes_off;
    uint32_t max_frame_bytes;
    bool open;
} pr_segment_t;

typedef enum {
    PR_INPUT_UNKNOWN = 0,
    PR_INPUT_FLASH_DIRECT,
    PR_INPUT_PSRAM_COPY,
} pr_input_mode_t;

typedef enum {
    PR_INPUT_OVERRIDE_AUTO = 0,
    PR_INPUT_OVERRIDE_FLASH_DIRECT = 1,
    PR_INPUT_OVERRIDE_PSRAM_COPY = 2,
} pr_input_override_t;

static pr_segment_t s_show;
static pr_segment_t s_scatter;
static jpeg_decoder_handle_t s_engine;
static uint8_t *s_out;
static size_t s_out_size;
static uint8_t *s_in;
static size_t s_in_size;
static uint32_t s_max_frame;
static bool s_ready;
static bool s_force_scratch;
static pr_input_mode_t s_input_mode;
static int s_input_override;
static bool s_warned_flash_input;
static bool s_warned_scratch;
static bool s_warned_input_alloc;
static bool s_warned_scratch_alloc;
static bool s_warned_fail;
static flower_device_prerender_info_t s_info;

static uint32_t read_u32(const uint8_t *p)
{
    uint32_t value;
    memcpy(&value, p, sizeof(value));
    return value;
}

static bool direct_output_ok(const uint16_t *dst, size_t stride_px)
{
    if (stride_px != PRERENDER_WIDTH) return false;
    const size_t line = esp_cache_get_line_size_by_addr(dst);
    const size_t align = line ? line : 4u;
    if ((uintptr_t)dst & (align - 1u)) return false;
    if (PRERENDER_FRAME_BYTES & (align - 1u)) return false;
    return true;
}

static esp_err_t run_decode(const uint8_t *bits, uint32_t bits_size, uint8_t *out,
                            uint32_t out_cap, uint32_t *produced)
{
    const jpeg_decode_cfg_t cfg = {
        .output_format = JPEG_DECODE_OUT_FORMAT_RGB565,
        .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR, /* little-endian RGB565 */
        .conv_std = JPEG_YUV_RGB_CONV_STD_BT601,
    };
    *produced = 0;
    esp_err_t err = jpeg_decoder_process(s_engine, &cfg, bits, bits_size, out, out_cap,
                                         produced);
    if (err == ESP_OK && *produced != PRERENDER_FRAME_BYTES) {
        return ESP_ERR_INVALID_SIZE;
    }
    return err;
}

static bool ensure_input_buffer(void)
{
    if (s_in && s_in_size >= s_max_frame) return true;
    if (s_in) {
        free(s_in);
        s_in = NULL;
        s_in_size = 0;
    }
    jpeg_decode_memory_alloc_cfg_t in_cfg = {
        .buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER,
    };
    s_in = (uint8_t *)jpeg_alloc_decoder_mem(s_max_frame, &in_cfg, &s_in_size);
    if (!s_in || s_in_size < s_max_frame) {
        if (s_in) free(s_in);
        s_in = NULL;
        s_in_size = 0;
        if (!s_warned_input_alloc) {
            s_warned_input_alloc = true;
            ESP_LOGW(PRERENDER_LOG_TAG, "flower_prerender input buffer unavailable");
        }
        return false;
    }
    return true;
}

static bool copy_mapped_input(const uint8_t *mapped_bits, uint32_t size)
{
    if (!ensure_input_buffer() || size > s_in_size) return false;
    memcpy(s_in, mapped_bits, size);
    return true;
}

static bool ensure_scratch_buffer(void)
{
    if (s_out && s_out_size >= PRERENDER_FRAME_BYTES) return true;
    if (s_out) {
        free(s_out);
        s_out = NULL;
        s_out_size = 0;
    }
    jpeg_decode_memory_alloc_cfg_t out_cfg = {
        .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER,
    };
    s_out = (uint8_t *)jpeg_alloc_decoder_mem(PRERENDER_FRAME_BYTES, &out_cfg, &s_out_size);
    if (!s_out || s_out_size < PRERENDER_FRAME_BYTES) {
        if (s_out) free(s_out);
        s_out = NULL;
        s_out_size = 0;
        if (!s_warned_scratch_alloc) {
            s_warned_scratch_alloc = true;
            ESP_LOGW(PRERENDER_LOG_TAG, "flower_prerender output scratch alloc failed");
        }
        return false;
    }
    return true;
}

static bool copy_scratch_to_target(const uint8_t *out, uint16_t *dst, size_t stride_px)
{
    const uint16_t *src = (const uint16_t *)out;
    if (stride_px == PRERENDER_WIDTH) {
        raylib_lite_rgb565_copy(dst, src, (size_t)PRERENDER_WIDTH * PRERENDER_HEIGHT);
        return true;
    }
    for (uint32_t y = 0; y < PRERENDER_HEIGHT; ++y) {
        raylib_lite_rgb565_copy(dst + (size_t)y * stride_px,
                                src + (size_t)y * PRERENDER_WIDTH, PRERENDER_WIDTH);
    }
    return true;
}

static const pr_segment_t *segment_for(uint32_t frame_index, uint32_t *local_index)
{
    if (frame_index < s_show.frame_count) {
        if (!s_show.open) return NULL;
        *local_index = frame_index;
        return &s_show;
    }
    frame_index -= s_show.frame_count;
    if (frame_index < s_scatter.frame_count) {
        if (!s_scatter.open) return NULL;
        *local_index = frame_index;
        return &s_scatter;
    }
    return NULL;
}

static bool flower_device_prerender_cb(void *user, uint32_t frame_index, uint16_t *dst,
                                       size_t stride_px)
{
    (void)user;
    uint32_t local = 0;
    const pr_segment_t *seg = segment_for(frame_index, &local);
    if (!s_ready || !seg || !dst || stride_px < PRERENDER_WIDTH) {
        return false;
    }
    const uint32_t offset =
        read_u32(seg->table + seg->offsets_off + local * 4u);
    const uint32_t size = read_u32(seg->table + seg->sizes_off + local * 4u);
    if (offset < PRERENDER_HEADER_SIZE || !size || size > s_max_frame ||
        (uint64_t)offset + size > seg->total_bytes) {
        return false;
    }

    /* The mapped partition keeps the JPEG bits in flash; only the read
     * fallback (mmap unavailable) copies them into PSRAM here. */
    const uint8_t *mapped_bits = NULL;
    if (seg->map_base) {
        if (offset > seg->entry_size || size > seg->entry_size - offset) {
            return false;
        }
        mapped_bits = seg->map_base + offset;
    } else {
        if (!ensure_input_buffer() || size > s_in_size) return false;
        if (!flower_device_data_read(seg->asset_name, offset, s_in, size)) {
            if (!s_warned_fail) {
                s_warned_fail = true;
                ESP_LOGW(PRERENDER_LOG_TAG, "flower_prerender read frame=%lu failed",
                         (unsigned long)frame_index);
            }
            return false;
        }
    }

    const bool can_direct = !s_force_scratch && direct_output_ok(dst, stride_px);
    bool want_direct = can_direct;
    uint8_t *out = NULL;
    uint32_t out_cap = 0;
    if (want_direct) {
        out = (uint8_t *)dst;
        out_cap = PRERENDER_FRAME_BYTES;
    } else {
        if (!ensure_scratch_buffer()) return false;
        out = s_out;
        out_cap = (uint32_t)s_out_size;
    }

    /* Prefer decoding straight from the mapped flash pointer. If the engine
     * rejects that input (e.g. DMA cannot fetch from the flash mapping), copy
     * the bits into the lazily allocated PSRAM buffer and remember the
     * working strategy so later frames skip the failed attempt. */
    const uint8_t *bits = NULL;
    bool input_is_copy = false;
    const bool force_copy =
        s_input_override == PR_INPUT_OVERRIDE_PSRAM_COPY ||
        (s_input_override == PR_INPUT_OVERRIDE_AUTO &&
         s_input_mode == PR_INPUT_PSRAM_COPY);
    if (!mapped_bits) {
        bits = s_in;
        input_is_copy = true;
    } else if (force_copy) {
        if (!copy_mapped_input(mapped_bits, size)) return false;
        bits = s_in;
        input_is_copy = true;
    } else {
        bits = mapped_bits;
    }

    uint32_t produced = 0;
    esp_err_t err = run_decode(bits, size, out, out_cap, &produced);
    const esp_err_t first_err = err;

    if (err != ESP_OK && mapped_bits && !input_is_copy) {
        if (!s_warned_flash_input) {
            s_warned_flash_input = true;
            ESP_LOGW(PRERENDER_LOG_TAG,
                     "flower_prerender direct flash input failed err=%d; using psram copy",
                     (int)first_err);
        }
        if (copy_mapped_input(mapped_bits, size)) {
            input_is_copy = true;
            bits = s_in;
            err = run_decode(bits, size, out, out_cap, &produced);
        }
    }

    /* Direct framebuffer output rejected: retry the same bitstream into the
     * lazily allocated PSRAM scratch buffer, then copy with the PIE RGB565
     * routine. */
    if (err != ESP_OK && want_direct) {
        if (ensure_scratch_buffer()) {
            esp_err_t scratch_err = run_decode(bits, size, s_out, (uint32_t)s_out_size,
                                               &produced);
            if (scratch_err == ESP_OK) {
                err = ESP_OK;
                want_direct = false;
                out = s_out;
                if (!s_warned_scratch) {
                    s_warned_scratch = true;
                    ESP_LOGW(PRERENDER_LOG_TAG,
                             "flower_prerender output scratch first_err=%d",
                             (int)first_err);
                }
            } else {
                err = scratch_err;
            }
        }
    }

    if (err != ESP_OK) {
        if (!s_warned_fail) {
            s_warned_fail = true;
            ESP_LOGW(PRERENDER_LOG_TAG, "flower_prerender decode frame=%lu err=%d",
                     (unsigned long)frame_index, (int)err);
        }
        return false;
    }
    /* Remember the working input/output combination for subsequent frames. */
    if (mapped_bits) {
        s_input_mode = input_is_copy ? PR_INPUT_PSRAM_COPY : PR_INPUT_FLASH_DIRECT;
    }
    s_force_scratch = !want_direct;
    if (want_direct) return true;
    return copy_scratch_to_target(out, dst, stride_px);
}

static void fallback_log_warn(const char *what, int err)
{
    if (!s_warned_fail) {
        s_warned_fail = true;
        ESP_LOGW(PRERENDER_LOG_TAG, "flower_prerender %s failed err=%d", what, err);
    }
}

static bool open_segment(const char *name, uint32_t expected_frames, pr_segment_t *seg)
{
    memset(seg, 0, sizeof(*seg));
    seg->table = seg->table_copy;
    uint32_t entry_offset = 0, entry_size = 0;
    if (!flower_device_data_lookup(name, &entry_offset, &entry_size)) {
        ESP_LOGW(PRERENDER_LOG_TAG, "flower_prerender asset %s missing", name);
        return false;
    }
    (void)entry_offset;
    if (entry_size < PRERENDER_HEADER_SIZE || entry_size < sizeof(pr_header_t)) {
        fallback_log_warn("header", (int)ESP_ERR_INVALID_SIZE);
        return false;
    }
    const void *mapped = NULL;
    uint32_t mapped_size = 0;
    if (flower_device_data_ptr(name, &mapped, &mapped_size) && mapped &&
        mapped_size == entry_size) {
        /* Copy the header/offset/size table out of the partition map so it
         * stays valid across a later unmap; map_base is only used for the
         * per-frame JPEG bits. */
        memcpy(seg->table_copy, mapped, PRERENDER_HEADER_SIZE);
        seg->map_base = (const uint8_t *)mapped;
    } else if (!flower_device_data_read(name, 0, seg->table_copy, PRERENDER_HEADER_SIZE)) {
        fallback_log_warn("header", (int)ESP_FAIL);
        memset(seg, 0, sizeof(*seg));
        seg->table = seg->table_copy;
        return false;
    }
    seg->table = seg->table_copy;
    pr_header_t header;
    memcpy(&header, seg->table, sizeof(header));
    const uint32_t offsets_off = PRERENDER_OFFSETS_OFFSET;
    const uint32_t sizes_off = offsets_off + expected_frames * 4u;
    const uint32_t dict_end = sizes_off + expected_frames * 4u;
    const bool valid = header.magic == PRERENDER_MAGIC &&
        header.version == PRERENDER_VERSION &&
        header.header_size == PRERENDER_HEADER_SIZE &&
        header.frame_count == expected_frames &&
        header.width == PRERENDER_WIDTH && header.height == PRERENDER_HEIGHT &&
        header.subsampling == 0u && header.flags == 0u &&
        header.total_bytes >= PRERENDER_HEADER_SIZE &&
        dict_end <= PRERENDER_HEADER_SIZE &&
        (uint64_t)header.total_bytes <= entry_size &&
        header.payload_bytes == header.total_bytes - PRERENDER_HEADER_SIZE &&
        header.max_frame_bytes > 0u && header.max_frame_bytes <= header.total_bytes;
    if (!valid) {
        fallback_log_warn("header-validate", (int)ESP_ERR_INVALID_ARG);
        memset(seg, 0, sizeof(*seg));
        seg->table = seg->table_copy;
        return false;
    }
    for (uint32_t i = 0; i < expected_frames; ++i) {
        const uint32_t off = read_u32(seg->table + offsets_off + i * 4u);
        const uint32_t size = read_u32(seg->table + sizes_off + i * 4u);
        if (off < PRERENDER_HEADER_SIZE || !size || size > header.max_frame_bytes ||
            (uint64_t)off + size > header.total_bytes) {
            fallback_log_warn("frame-table", (int)ESP_ERR_INVALID_ARG);
            memset(seg, 0, sizeof(*seg));
            seg->table = seg->table_copy;
            return false;
        }
    }
    seg->asset_name = name;
    seg->entry_size = entry_size;
    seg->total_bytes = header.total_bytes;
    seg->frame_count = expected_frames;
    seg->offsets_off = offsets_off;
    seg->sizes_off = sizes_off;
    seg->max_frame_bytes = header.max_frame_bytes;
    seg->open = true;
    return true;
}

static void close_segment(pr_segment_t *seg)
{
    memset(seg, 0, sizeof(*seg));
}

static void prerender_release_state(void)
{
    flower_frame_source_set(NULL, NULL);
    if (s_engine) {
        jpeg_del_decoder_engine(s_engine);
        s_engine = NULL;
    }
    if (s_out) {
        free(s_out);
        s_out = NULL;
    }
    s_out_size = 0;
    if (s_in) {
        free(s_in);
        s_in = NULL;
    }
    s_in_size = 0;
    s_max_frame = 0;
    close_segment(&s_show);
    close_segment(&s_scatter);
    s_ready = false;
    s_force_scratch = false;
    s_input_mode = PR_INPUT_UNKNOWN;
    s_warned_flash_input = false;
    s_warned_scratch = false;
    s_warned_input_alloc = false;
    s_warned_scratch_alloc = false;
    s_warned_fail = false;
    memset(&s_info, 0, sizeof(s_info));
}

bool flower_device_prerender_init(void)
{
    if (s_ready) return true;
    memset(&s_info, 0, sizeof(s_info));
    if (!open_segment(PRERENDER_SHOW_ASSET_NAME, PRERENDER_SHOW_FRAMES, &s_show)) {
        return false;
    }
    if (!open_segment(PRERENDER_SCATTER_ASSET_NAME, PRERENDER_SCATTER_FRAMES,
                      &s_scatter)) {
        close_segment(&s_show);
        return false;
    }
    jpeg_decode_engine_cfg_t engine_cfg = {
        .intr_priority = 0,
        .timeout_ms = PRERENDER_JPEG_TIMEOUT_MS,
    };
    if (jpeg_new_decoder_engine(&engine_cfg, &s_engine) != ESP_OK || !s_engine) {
        fallback_log_warn("engine", (int)ESP_FAIL);
        prerender_release_state();
        return false;
    }
    uint32_t max_frame = s_show.max_frame_bytes;
    if (s_scatter.max_frame_bytes > max_frame) max_frame = s_scatter.max_frame_bytes;
    /* Input and output scratch buffers are allocated lazily on first use:
     * direct framebuffer output normally needs no output scratch at all. */
    s_max_frame = max_frame;
    s_info.asset_bytes = s_show.entry_size + s_scatter.entry_size;
    s_info.max_frame_bytes = max_frame;
    s_info.frame_count = PRERENDER_TOTAL_FRAMES;
    s_info.ready = true;
    s_ready = true;
    flower_frame_source_set(flower_device_prerender_cb, NULL);
    return true;
}

void flower_device_prerender_shutdown(void)
{
    if (!s_ready && !s_engine && !s_show.open && !s_scatter.open &&
        !s_out && !s_in) {
        return;
    }
    prerender_release_state();
}

void flower_device_prerender_get_info(flower_device_prerender_info_t *out)
{
    if (!out) return;
    *out = s_info;
}

void flower_device_prerender_set_input_override(int mode)
{
    if (mode < PR_INPUT_OVERRIDE_AUTO || mode > PR_INPUT_OVERRIDE_PSRAM_COPY) {
        return;
    }
    s_input_override = mode;
    s_input_mode = PR_INPUT_UNKNOWN;
    s_warned_flash_input = false;
}

void flower_device_prerender_prepare_unmap(void)
{
    /* The frame offset tables live in table_copy; only the per-frame JPEG
     * mapping pointers need clearing before the partition is unmapped. */
    s_show.map_base = NULL;
    s_scatter.map_base = NULL;
}

void flower_device_prerender_rebind_mapping(void)
{
    pr_segment_t *segments[2] = {&s_show, &s_scatter};
    for (int i = 0; i < 2; ++i) {
        pr_segment_t *seg = segments[i];
        seg->map_base = NULL;
        if (!seg->open || !seg->asset_name) continue;
        const void *mapped = NULL;
        uint32_t mapped_size = 0;
        if (flower_device_data_ptr(seg->asset_name, &mapped, &mapped_size) &&
            mapped && mapped_size == seg->entry_size) {
            seg->map_base = (const uint8_t *)mapped;
        }
    }
    ESP_LOGI(PRERENDER_LOG_TAG, "flower_prerender rebind show=%d scatter=%d",
             s_show.map_base ? 1 : 0, s_scatter.map_base ? 1 : 0);
}
