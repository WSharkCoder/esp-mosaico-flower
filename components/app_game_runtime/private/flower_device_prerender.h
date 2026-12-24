// SPDX-License-Identifier: Apache-2.0
/* Device-only hardware JPEG frame source for the prerecorded show..reveal
 * segment (81 frames, design_t 0.60..3.2667 s). Installs itself through
 * flower_frame_source_set during render_assets_init; any decode failure
 * returns false and the live fast compositor renders that frame. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t asset_bytes;    /* data-partition prerender asset size */
    uint32_t max_frame_bytes;
    uint32_t frame_count;
    bool ready;
} flower_device_prerender_info_t;

bool flower_device_prerender_init(void);
void flower_device_prerender_shutdown(void);
void flower_device_prerender_get_info(flower_device_prerender_info_t *out);
/* Diagnostic override: 0=auto (default), 1=force mapped flash direct,
 * 2=force PSRAM copy before decode. Resets the remembered input mode. */
void flower_device_prerender_set_input_override(int mode);
/* Diagnostic mapping controls: clear per-segment mapped pointers before the
 * caller unmaps the partition, then rebind them after remapping. The frame
 * offset table is always held in a local copy, so unmap keeps frames working
 * through the read fallback. */
void flower_device_prerender_prepare_unmap(void);
void flower_device_prerender_rebind_mapping(void);

#ifdef __cplusplus
}
#endif
