// SPDX-License-Identifier: Apache-2.0
/* Device-only compressed atlas staging: read the build-time zlib atlases
 * (petals.dat.z / hero.dat.z / fx.dat.z) from the flower_res data partition,
 * inflate them into PSRAM and register the raw names as Engine assets before
 * render_assets_init opens them. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t inflate_us;       /* total inflate + registration time */
    uint32_t compressed_bytes; /* sum of data-partition .dat.z payload sizes */
    uint32_t raw_bytes;        /* sum of decompressed atlas sizes in PSRAM */
    uint8_t atlas_count;       /* number of atlases prepared */
    uint8_t ready;
} flower_device_assets_info_t;

/* Idempotent. Allocates persistent PSRAM buffers; returns false on any
 * validation/inflate/allocation failure (partial buffers are released). */
bool flower_device_assets_prepare(void);
void flower_device_assets_shutdown(void);
void flower_device_assets_get_info(flower_device_assets_info_t *out);

#ifdef __cplusplus
}
#endif
