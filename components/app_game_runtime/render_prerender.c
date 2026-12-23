// SPDX-License-Identifier: Apache-2.0
/* Inert-by-default seam for swapping only show..reveal (design_t 0.60..
 * 3.2667 s, 81 30 Hz frames) to a prerecorded RGB565 frame source. The live
 * fast compositor remains unchanged when no source is installed. */
#include <math.h>
#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#endif
#include "private/render_prerender.h"
#include "include/flower_frame_source.h"

static flower_frame_source_fn s_source_fn;
static void *s_source_user;

#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak))
#endif
bool flower_frame_source_provide(uint32_t frame_index, uint16_t *dst,
                                 size_t stride_px)
{
    (void)frame_index;
    (void)dst;
    (void)stride_px;
    return false;
}

void flower_frame_source_set(flower_frame_source_fn fn, void *user)
{
    s_source_fn = fn;
    s_source_user = user;
}

bool flower_prerender_try_draw(render_ctx_t *ctx, const app_game_snapshot_t *snap)
{
    if (!ctx || !snap || !snap->active || ctx->coverage_mode) return false;
    const float t = snap->design_t;
    uint32_t frame_index = 0u;
    int k = (int)lroundf((t - FLOWER_FRAME_SOURCE_FIRST_T) *
                         FLOWER_FRAME_SOURCE_TICK_HZ);
    if (k >= (int)FLOWER_FRAME_SOURCE_FIRST_TICK &&
        k <= (int)FLOWER_FRAME_SOURCE_LAST_TICK) {
        const float tick_t = FLOWER_FRAME_SOURCE_FIRST_T +
                             (float)k / FLOWER_FRAME_SOURCE_TICK_HZ;
        if (fabsf(t - tick_t) > 0.002f) return false;
        frame_index = (uint32_t)k;
    } else if (snap->has_shake2) {
        const int ks = (int)lroundf((t - snap->t_shake2) *
                                    FLOWER_FRAME_SOURCE_SCATTER_TICK_HZ);
        if (ks < 0 || ks >= (int)FLOWER_FRAME_SOURCE_SCATTER_FRAME_COUNT) return false;
        const float tick_t = snap->t_shake2 +
                             (float)ks / FLOWER_FRAME_SOURCE_SCATTER_TICK_HZ;
        if (fabsf(t - tick_t) > 0.002f) return false;
        frame_index = FLOWER_FRAME_SOURCE_SCATTER_INDEX_BASE + (uint32_t)ks;
    } else {
        return false;
    }
    uint16_t *dst = NULL;
    size_t stride = 0;
    if (!render_fast_get_frame_target(ctx, &dst, &stride)) return false;
#if defined(ESP_PLATFORM)
    const uint64_t start_us = esp_timer_get_time();
#endif
    const bool supplied = s_source_fn
        ? s_source_fn(s_source_user, frame_index, dst, stride)
        : flower_frame_source_provide(frame_index, dst, stride);
    if (!supplied) return false;
#if defined(ESP_PLATFORM)
    const uint64_t end_us = esp_timer_get_time();
    const uint64_t delta = end_us >= start_us ? end_us - start_us : 0;
    const uint32_t decode_us = delta > UINT32_MAX ? UINT32_MAX : (uint32_t)delta;
    render_fast_note_prerender_ex(ctx, decode_us);
#else
    render_fast_note_prerender(ctx);
#endif
    return true;
}
