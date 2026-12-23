// SPDX-License-Identifier: Apache-2.0
/* Optional prerecorded frame source seam for the front segment
 * SHOW -> REVEAL (design_t = 0.60 .. 3.2667 s, 81 frames at 30 Hz) and the
 * post-rest scatter segment (46 frames relative to t_shake2). The live
 * renderer remains the default when no source is installed. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FLOWER_FRAME_SOURCE_FIRST_TICK 0u
#define FLOWER_FRAME_SOURCE_LAST_TICK 80u
#define FLOWER_FRAME_SOURCE_FRAME_COUNT 81u
#define FLOWER_FRAME_SOURCE_FIRST_T 0.60f
#define FLOWER_FRAME_SOURCE_LAST_T 3.2666667f
#define FLOWER_FRAME_SOURCE_TICK_HZ 30.0f

/* Second prerecorded segment: SHAKE #2 scatter, indexed by the relative tick
 * ks = round((t - snap->t_shake2) * 30) in 0..45 (t_shake2 .. t_shake2 +
 * 1.5 s). Frame indices continue after the show..reveal range as 81 + ks. */
#define FLOWER_FRAME_SOURCE_SCATTER_FRAME_COUNT 46u
#define FLOWER_FRAME_SOURCE_SCATTER_INDEX_BASE 81u
#define FLOWER_FRAME_SOURCE_SCATTER_TICK_HZ 30.0f

/* Return true when one 480x480 RGB565 frame was written to dst (row stride
 * stride_px pixels). Returning false falls back to the live compositor. */
typedef bool (*flower_frame_source_fn)(void *user, uint32_t frame_index,
                                       uint16_t *dst, size_t stride_px);

/* Install/clear the source. Thread: initialized before first render or called
 * on the game-loop thread. NULL restores live rendering. */
void flower_frame_source_set(flower_frame_source_fn fn, void *user);

/* Build-time provider hook: define a strong definition of this symbol in a
 * new source file to supply frames without calling the setter. The weak
 * default in render_prerender.c is inert (returns false). */
bool flower_frame_source_provide(uint32_t frame_index, uint16_t *dst,
                                 size_t stride_px);

#ifdef __cplusplus
}
#endif
