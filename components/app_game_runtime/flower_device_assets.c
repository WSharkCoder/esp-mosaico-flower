// SPDX-License-Identifier: Apache-2.0
/* Device-only build-time compressed atlas loader. The System Update data
 * partition (`flower_res`) stores petals.dat.z / hero.dat.z / fx.dat.z packed
 * as FLZ1 containers by tools/build_data_partition.py (using the cropped
 * device frame subsets from assets_src/prepare_assets.py). At startup
 * (OFF/black screen) this module inflates each compressed block once into
 * persistent PSRAM and registers the raw names with the Engine asset table so
 * the atlases load zero-copy from PSRAM. Compressed bytes are fed to tinfl
 * directly from the memory-mapped partition, so no full-size compressed
 * staging buffer is allocated. */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "private/flower_device_assets.h"
#include "private/flower_device_data.h"
#include "raylib_lite_assets.h"
#include "miniz.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"

#define FLOWER_ASSET_LOG_TAG "flower"
#define FLZ_MAGIC 0x315A4C46u /* "FLZ1" */
#define FLZ_VERSION 1u
#define FLZ_ATLAS_COUNT 3u
/* Only used when the partition map is unavailable (read fallback). */
#define FLZ_FALLBACK_CHUNK_BYTES 16384u

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint32_t raw_size;
    uint32_t zlib_size;
    uint32_t crc32;
} flz_header_t;

static const struct {
    const char *packed;
    const char *raw;
} s_atlas_names[FLZ_ATLAS_COUNT] = {
    {"petals.dat.z", "petals.dat"},
    {"hero.dat.z", "hero.dat"},
    {"fx.dat.z", "fx.dat"},
};

static uint8_t *s_raw[FLZ_ATLAS_COUNT];
static uint32_t s_raw_size[FLZ_ATLAS_COUNT];
static flower_device_assets_info_t s_info;
static bool s_prepared;

static bool inflate_atlas(const char *packed, const char *raw_name,
                          tinfl_decompressor *dec, uint8_t **out_raw,
                          uint32_t *out_size, uint32_t *out_packed_size)
{
    uint32_t entry_offset = 0, entry_size = 0;
    if (!flower_device_data_lookup(packed, &entry_offset, &entry_size)) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset missing %s", packed);
        return false;
    }
    (void)entry_offset;
    bool ok = false;
    uint8_t *raw = NULL;
    uint8_t *chunk = NULL;
    if (entry_size < sizeof(flz_header_t)) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s header truncated", packed);
        goto done;
    }
    const void *mapped = NULL;
    uint32_t mapped_size = 0;
    const bool has_map =
        flower_device_data_ptr(packed, &mapped, &mapped_size) && mapped != NULL &&
        mapped_size == entry_size;
    flz_header_t header;
    if (has_map) {
        memcpy(&header, mapped, sizeof(header));
    } else if (!flower_device_data_read(packed, 0, &header, sizeof(header))) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s header read failed", packed);
        goto done;
    }
    if (header.magic != FLZ_MAGIC || header.version != FLZ_VERSION ||
        header.flags != 0u || !header.raw_size || !header.zlib_size ||
        (uint64_t)sizeof(header) + header.zlib_size > entry_size) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s bad FLZ header", packed);
        goto done;
    }
    raw = (uint8_t *)heap_caps_malloc(header.raw_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!raw) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s alloc %lu failed", packed,
                 (unsigned long)header.raw_size);
        goto done;
    }
    const uint8_t *src_chunk = NULL;
    uint32_t chunk_len = 0;
    uint32_t chunk_off = 0;
    uint32_t source_remaining = 0;
    uint32_t source_pos = sizeof(header);
    if (has_map) {
        src_chunk = (const uint8_t *)mapped + sizeof(header);
        chunk_len = header.zlib_size;
    } else {
        chunk = (uint8_t *)heap_caps_malloc(FLZ_FALLBACK_CHUNK_BYTES,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!chunk) {
            ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s packed alloc %lu failed",
                     packed, (unsigned long)FLZ_FALLBACK_CHUNK_BYTES);
            goto done;
        }
        src_chunk = chunk;
        source_remaining = header.zlib_size;
    }
    tinfl_init(dec);
    uint32_t out_pos = 0;
    tinfl_status status = TINFL_STATUS_FAILED;
    for (;;) {
        if (chunk_off == chunk_len) {
            if (!source_remaining) {
                status = TINFL_STATUS_FAILED;
                break;
            }
            uint32_t want = source_remaining < FLZ_FALLBACK_CHUNK_BYTES
                                ? source_remaining
                                : FLZ_FALLBACK_CHUNK_BYTES;
            if (!flower_device_data_read(packed, source_pos, chunk, want)) {
                ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s read failed", packed);
                status = TINFL_STATUS_FAILED;
                break;
            }
            source_pos += want;
            source_remaining -= want;
            chunk_len = want;
            chunk_off = 0;
        }
        size_t in_avail = (size_t)(chunk_len - chunk_off);
        size_t out_avail = (size_t)(header.raw_size - out_pos);
        uint32_t flags = TINFL_FLAG_PARSE_ZLIB_HEADER |
                         TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF;
        if (source_remaining > 0) flags |= TINFL_FLAG_HAS_MORE_INPUT;
        status = tinfl_decompress(dec, src_chunk + chunk_off, &in_avail, raw,
                                  raw + out_pos, &out_avail, flags);
        chunk_off += (uint32_t)in_avail;
        out_pos += (uint32_t)out_avail;
        if (status == TINFL_STATUS_DONE) break;
        if (status < TINFL_STATUS_DONE) break;
        /* Never spin without progress (or on an undersized output buffer). */
        if ((!in_avail && !out_avail) ||
            (status == TINFL_STATUS_NEEDS_MORE_INPUT && !in_avail &&
             chunk_off < chunk_len) ||
            (status == TINFL_STATUS_HAS_MORE_OUTPUT && !out_avail) ||
            (status != TINFL_STATUS_NEEDS_MORE_INPUT &&
             status != TINFL_STATUS_HAS_MORE_OUTPUT)) {
            status = TINFL_STATUS_FAILED;
            break;
        }
    }
    if (status != TINFL_STATUS_DONE || out_pos != header.raw_size) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s inflate failed (%d, %lu/%lu)",
                 packed, (int)status, (unsigned long)out_pos,
                 (unsigned long)header.raw_size);
        goto done;
    }
    if (esp_rom_crc32_le(0u, raw, header.raw_size) != header.crc32) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s crc mismatch", packed);
        goto done;
    }
    if (raylib_lite_asset_register_memory(raw_name, raw, header.raw_size) !=
        RAYLIB_LITE_OK) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset %s register failed", raw_name);
        goto done;
    }
    *out_raw = raw;
    *out_size = header.raw_size;
    *out_packed_size = entry_size;
    raw = NULL;
    ok = true;
done:
    if (chunk) heap_caps_free(chunk);
    if (raw) heap_caps_free(raw);
    return ok;
}

bool flower_device_assets_prepare(void)
{
    if (s_prepared) return true;
    memset(s_raw, 0, sizeof(s_raw));
    memset(s_raw_size, 0, sizeof(s_raw_size));
    memset(&s_info, 0, sizeof(s_info));
    const uint64_t start_us = (uint64_t)esp_timer_get_time();
    tinfl_decompressor *dec =
        (tinfl_decompressor *)heap_caps_malloc(sizeof(*dec),
                                               MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!dec) {
        dec = (tinfl_decompressor *)heap_caps_malloc(
            sizeof(*dec), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!dec) {
        ESP_LOGE(FLOWER_ASSET_LOG_TAG, "flower_asset inflate state alloc failed");
        return false;
    }
    bool ok = true;
    for (uint32_t i = 0; i < FLZ_ATLAS_COUNT; ++i) {
        uint8_t *raw = NULL;
        uint32_t raw_size = 0, packed_size = 0;
        if (!inflate_atlas(s_atlas_names[i].packed, s_atlas_names[i].raw, dec, &raw,
                           &raw_size, &packed_size)) {
            ok = false;
            break;
        }
        s_raw[i] = raw;
        s_raw_size[i] = raw_size;
        s_info.compressed_bytes += packed_size;
        s_info.raw_bytes += raw_size;
        s_info.atlas_count++;
    }
    heap_caps_free(dec);
    if (!ok) {
        for (uint32_t i = 0; i < FLZ_ATLAS_COUNT; ++i) {
            if (s_raw[i]) heap_caps_free(s_raw[i]);
            s_raw[i] = NULL;
            s_raw_size[i] = 0;
        }
        memset(&s_info, 0, sizeof(s_info));
        return false;
    }
    const uint64_t end_us = (uint64_t)esp_timer_get_time();
    const uint64_t elapsed = end_us >= start_us ? end_us - start_us : 0;
    s_info.inflate_us = elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed;
    s_info.ready = 1;
    s_prepared = true;
    return true;
}

void flower_device_assets_shutdown(void)
{
    for (uint32_t i = 0; i < FLZ_ATLAS_COUNT; ++i) {
        if (s_raw[i]) heap_caps_free(s_raw[i]);
        s_raw[i] = NULL;
        s_raw_size[i] = 0;
    }
    memset(&s_info, 0, sizeof(s_info));
    s_prepared = false;
}

void flower_device_assets_get_info(flower_device_assets_info_t *out)
{
    if (!out) return;
    *out = s_info;
}
