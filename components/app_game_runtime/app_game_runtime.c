// SPDX-License-Identifier: Apache-2.0
/* Engine adapter: lifecycle, Host/device input mapping, frame rendering and
 * diagnostics for the v11 flower effect. All timing/state lives in app_game. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "include/app_game_runtime.h"
/* Engine Host accepts source lists, not component include paths. Reference only
 * the model's public header so these translation units work on both targets. */
#include "../app_game/include/app_game.h"
#include "private/game_config.h"
#include "private/render_internal.h"
#include "private/render_prerender.h"
#include "raylib_lite_raylib.h"
#if defined(ESP_PLATFORM)
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "private/flower_device_assets.h"
#include "private/flower_device_prerender.h"
#include "private/flower_perf.h"
#endif
#ifdef FLOWER_BENCH_DEVICE
#include "flower_bench.h"
#include "private/flower_probe.h"
#endif

/* Host action codes (see README "Host input"): 0/1 left/right (A/D) and 9
 * strafe-right (E) sway left/right; 5 back (S), 7 sprint (Shift) and 8
 * strafe-left (Q) sway up/down; 2 jump (Space/W) and 6 fire (F) shake.
 * Direct codes: 10 shake, 11 sway up/down, 12 sway left/right, 13 tap at the
 * design point, 100 toggle coverage-only layer (Host verification). */
enum {
    HOST_ACTION_SHAKE = 10,
    HOST_ACTION_SWAY_UD = 11,
    HOST_ACTION_SWAY_LR = 12,
    HOST_ACTION_TAP = 13,
    HOST_ACTION_HELD_COUNT = 128,
    HOST_TAP_X = 240,
    HOST_TAP_Y = 392,
};

typedef struct {
    app_game_handle_t game;
    render_ctx_t render;
    bool held[HOST_ACTION_HELD_COUNT];
#if defined(ESP_PLATFORM)
    bool heavy_init_pending;
    bool heavy_init_failed;
    bool boot_intro_active;
    uint64_t boot_start_us;
#endif
} host_state_t;

#if defined(ESP_PLATFORM)
/* Device profiling is opt-in and silent by default. The bench RPC arms it;
 * armed frames accumulate closed phase/all/rest-window summaries in RAM and
 * log nothing. A single `perf` RPC drains the summaries once. Per-frame work
 * while unarmed is one bool test (no timer reads, no logging, no allocation).
 * Rest adds non-overlapping 2 s windows (up to 16 per rest phase) so soak
 * runs can report early override ticks and steady windows separately.
 * "px_avg" is opaque_px + blend_px (pixels actually composed). */
#define FLOWER_PERF_LOG_TAG "flower"
#define FLOWER_PERF_PHASE_COUNT 15u
#define FLOWER_PERF_HIST_BINS 897u
#define FLOWER_PERF_BIN_B1 640u
#define FLOWER_PERF_BIN_B2 704u
#define FLOWER_PERF_BIN_B3 768u
#define FLOWER_PERF_BIN_B4 832u
#define FLOWER_PERF_BIN_OVERFLOW 896u
#define FLOWER_PERF_SLOW_RENDER_US 33000u
#define FLOWER_PERF_SLOW_GAP_US 33300u
#define FLOWER_PERF_REST_INTERVAL_US 2000000u
#define FLOWER_PERF_MAX_REST_WINDOWS 16u
#define FLOWER_PERF_MAX_SUMMARIES 48u

typedef struct {
    uint32_t frames;
    uint64_t render_sum_us;
    uint32_t render_max_us;
    uint32_t gap_max_us;
    uint32_t slow_frames;
    uint64_t draws_sum;
    uint64_t px_sum;
    uint64_t fallback_sum;
    uint64_t wall_us;
    uint64_t design_span_us;
    float design_last_s;
    bool have_design;
    /* Round-2 per-frame component counters (sums; emitted as per-frame us). */
    uint64_t prerender_sum;
    uint64_t decode_sum_us;
    uint64_t copy_sum_us;
    uint64_t level_sum_us;
    uint64_t tick_sum_us;
    uint64_t sheen_sum_us;
    uint64_t finish_sum_us;
    uint64_t clear_sum_us;
    uint64_t confetti_sum_us;
    uint64_t pose_sum_us;
    uint64_t overlay_sum_us;
    uint64_t scrim_sum_us;
    uint64_t tap_sum_us;
    uint64_t vig_sum_us;
    uint64_t dark_sum_us;
    uint64_t finish_prep_sum_us;
    uint64_t finish_merge_sum_us;
    uint64_t finish_prim_sum_us;
    uint64_t prim_sum_us;
    uint64_t sway_fuse_sum_us;
    uint64_t sway_plain_sum_us;
    uint64_t sway_sheen_sum_us;
    uint64_t sway_glint_zero_sum;
    uint64_t sway_glint_tab_sum;
    uint64_t sway_glint_rare_sum;
    uint64_t sway_glint_noop_sum;
    uint64_t sway_main_sum_us;
    uint64_t sway_helper_sum_us;
    uint64_t sway_wait_sum_us;
    uint64_t sway_msync_sum_us;
    uint16_t hist[FLOWER_PERF_HIST_BINS];
} flower_perf_bucket_t;

typedef struct {
    const char *label;
    uint32_t frames;
    uint32_t render_avg_us;
    uint32_t render_p95_us;
    uint32_t render_max_us;
    uint32_t frame_gap_max_us;
    uint32_t slow_frames;
    uint32_t draws_avg;
    uint32_t px_avg;
    uint64_t fallback;
    uint32_t wall_ms;
    uint32_t design_ms;
    uint32_t prerender;
    uint32_t decode_us;
    uint32_t copy_us;
    uint32_t level_us;
    uint32_t tick_us;
    uint32_t sheen_us;
    uint32_t finish_us;
    uint32_t clear_us;
    uint32_t confetti_us;
    uint32_t pose_us;
    uint32_t overlay_us;
    uint32_t scrim_us;
    uint32_t tap_us;
    uint32_t vig_us;
    uint32_t dark_us;
    uint32_t finish_prep_us;
    uint32_t finish_merge_us;
    uint32_t finish_prim_us;
    uint32_t prim_us;
    uint32_t sway_fuse_us;
    uint32_t sway_plain_us;
    uint32_t sway_sheen_us;
    uint32_t sway_glint_zero;
    uint32_t sway_glint_tab;
    uint32_t sway_glint_rare;
    uint32_t sway_glint_noop;
    uint32_t sway_main_us;
    uint32_t sway_helper_us;
    uint32_t sway_wait_us;
    uint32_t sway_msync_us;
} flower_perf_summary_t;

typedef struct {
    bool armed;
    flower_perf_bucket_t phase;
    flower_perf_bucket_t all;
    flower_perf_bucket_t rest_window;
    flower_perf_summary_t summaries[FLOWER_PERF_MAX_SUMMARIES];
    uint32_t summary_count;
    uint32_t rest_window_count;
    int cur_phase;
    uint64_t last_entry_us;
    bool last_paused;
    uint64_t phase_periodic_us;
    bool saw_active;
    uint32_t update_count;
    uint64_t update_sum_us;
    uint32_t update_max_us;
} flower_perf_state_t;

static flower_perf_state_t s_perf;
static const char *const s_perf_phase_labels[FLOWER_PERF_PHASE_COUNT] = {
    "off", "show", "charge", "fire", "burst", "reveal", "rest", "scatter",
    "sway_ready", "sway_ud", "sway_lr", "sway_settle", "tap_text", "text_fade",
    "dark",
};

static int perf_phase_index(app_phase_t phase)
{
    const int value = (int)phase;
    return value >= 0 && value < (int)FLOWER_PERF_PHASE_COUNT ? value : 0;
}

static uint32_t perf_hist_index(uint32_t us)
{
    if (us < 64000u) return us / 100u;
    if (us < 128000u) return FLOWER_PERF_BIN_B1 + (us - 64000u) / 1000u;
    if (us < 256000u) return FLOWER_PERF_BIN_B2 + (us - 128000u) / 2000u;
    if (us < 512000u) return FLOWER_PERF_BIN_B3 + (us - 256000u) / 4000u;
    if (us < 1024000u) return FLOWER_PERF_BIN_B4 + (us - 512000u) / 8000u;
    return FLOWER_PERF_BIN_OVERFLOW;
}

static uint32_t perf_hist_upper(uint32_t bin, uint32_t max_us)
{
    if (bin < FLOWER_PERF_BIN_B1) return (bin + 1u) * 100u;
    if (bin < FLOWER_PERF_BIN_B2) {
        return 64000u + (bin - FLOWER_PERF_BIN_B1 + 1u) * 1000u;
    }
    if (bin < FLOWER_PERF_BIN_B3) {
        return 128000u + (bin - FLOWER_PERF_BIN_B2 + 1u) * 2000u;
    }
    if (bin < FLOWER_PERF_BIN_B4) {
        return 256000u + (bin - FLOWER_PERF_BIN_B3 + 1u) * 4000u;
    }
    if (bin < FLOWER_PERF_BIN_OVERFLOW) {
        return 512000u + (bin - FLOWER_PERF_BIN_B4 + 1u) * 8000u;
    }
    return max_us;
}

static uint32_t perf_p95_us(const flower_perf_bucket_t *bucket)
{
    if (!bucket->frames || !bucket->render_max_us) return 0;
    const uint64_t target = ((uint64_t)bucket->frames * 95u + 99u) / 100u;
    uint64_t accum = 0;
    for (uint32_t i = 0; i < FLOWER_PERF_HIST_BINS; ++i) {
        accum += bucket->hist[i];
        if (accum >= target) {
            const uint32_t upper = perf_hist_upper(i, bucket->render_max_us);
            return upper > bucket->render_max_us ? bucket->render_max_us : upper;
        }
    }
    return bucket->render_max_us;
}

static void perf_bucket_add(flower_perf_bucket_t *bucket, uint32_t render_us,
                            uint32_t gap_us, bool add_wall_gap, float design_t,
                            const render_fast_stats_t *fs)
{
    bucket->frames++;
    bucket->render_sum_us += render_us;
    if (render_us > bucket->render_max_us) bucket->render_max_us = render_us;
    if (gap_us > bucket->gap_max_us) bucket->gap_max_us = gap_us;
    if (render_us > FLOWER_PERF_SLOW_RENDER_US || gap_us > FLOWER_PERF_SLOW_GAP_US) {
        bucket->slow_frames++;
    }
    bucket->draws_sum += fs->draws;
    bucket->px_sum += (uint64_t)fs->opaque_px + (uint64_t)fs->blend_px;
    bucket->fallback_sum += fs->fallback;
    bucket->prerender_sum += fs->prerender;
    bucket->decode_sum_us += fs->decode_us;
    bucket->copy_sum_us += fs->copy_us;
    bucket->level_sum_us += fs->level_us;
    bucket->tick_sum_us += fs->tick_us;
    bucket->sheen_sum_us += fs->sheen_us;
    bucket->finish_sum_us += fs->finish_us;
    bucket->clear_sum_us += fs->clear_us;
    bucket->confetti_sum_us += fs->confetti_us;
    bucket->pose_sum_us += fs->pose_us;
    bucket->overlay_sum_us += fs->overlay_us;
    bucket->scrim_sum_us += fs->scrim_us;
    bucket->tap_sum_us += fs->tap_us;
    bucket->vig_sum_us += fs->vig_us;
    bucket->dark_sum_us += fs->dark_us;
    bucket->finish_prep_sum_us += fs->finish_prep_us;
    bucket->finish_merge_sum_us += fs->finish_merge_us;
    bucket->finish_prim_sum_us += fs->finish_prim_us;
    bucket->prim_sum_us += fs->prim_us;
    bucket->sway_fuse_sum_us += fs->sway_fuse_us;
    bucket->sway_plain_sum_us += fs->sway_plain_us;
    bucket->sway_sheen_sum_us += fs->sway_sheen_us;
    bucket->sway_glint_zero_sum += fs->sway_glint_zero;
    bucket->sway_glint_tab_sum += fs->sway_glint_tab;
    bucket->sway_glint_rare_sum += fs->sway_glint_rare;
    bucket->sway_glint_noop_sum += fs->sway_glint_noop;
    bucket->sway_main_sum_us += fs->sway_main_us;
    bucket->sway_helper_sum_us += fs->sway_helper_us;
    bucket->sway_wait_sum_us += fs->sway_wait_us;
    bucket->sway_msync_sum_us += fs->sway_msync_us;
    if (add_wall_gap) bucket->wall_us += gap_us;
    if (bucket->have_design) {
        const float delta = design_t - bucket->design_last_s;
        if (delta > 0.0f) {
            bucket->design_span_us += (uint64_t)((double)delta * 1000000.0 + 0.5);
        }
    }
    bucket->design_last_s = design_t;
    bucket->have_design = true;
    const uint32_t bin = perf_hist_index(render_us);
    if (bucket->hist[bin] != 0xFFFFu) bucket->hist[bin]++;
}

static flower_perf_summary_t perf_summarize(const flower_perf_bucket_t *bucket,
                                            const char *label)
{
    flower_perf_summary_t s;
    memset(&s, 0, sizeof(s));
    const uint32_t frames = bucket->frames;
    s.label = label;
    s.frames = frames;
    s.render_avg_us = frames
        ? (uint32_t)((bucket->render_sum_us + frames / 2u) / frames) : 0u;
    s.render_p95_us = perf_p95_us(bucket);
    s.render_max_us = bucket->render_max_us;
    s.frame_gap_max_us = bucket->gap_max_us;
    s.slow_frames = bucket->slow_frames;
    s.draws_avg = frames
        ? (uint32_t)((bucket->draws_sum + frames / 2u) / frames) : 0u;
    s.px_avg = frames
        ? (uint32_t)((bucket->px_sum + frames / 2u) / frames) : 0u;
    s.fallback = bucket->fallback_sum;
    s.wall_ms = (uint32_t)((bucket->wall_us + 500u) / 1000u);
    s.design_ms = (uint32_t)((bucket->design_span_us + 500u) / 1000u);
    s.prerender = (uint32_t)bucket->prerender_sum;
    s.decode_us = s.prerender
        ? (uint32_t)((bucket->decode_sum_us + s.prerender / 2u) / s.prerender) : 0u;
    s.copy_us = frames
        ? (uint32_t)((bucket->copy_sum_us + frames / 2u) / frames) : 0u;
    s.level_us = frames
        ? (uint32_t)((bucket->level_sum_us + frames / 2u) / frames) : 0u;
    s.tick_us = frames
        ? (uint32_t)((bucket->tick_sum_us + frames / 2u) / frames) : 0u;
    s.sheen_us = frames
        ? (uint32_t)((bucket->sheen_sum_us + frames / 2u) / frames) : 0u;
    s.finish_us = frames
        ? (uint32_t)((bucket->finish_sum_us + frames / 2u) / frames) : 0u;
    s.clear_us = frames
        ? (uint32_t)((bucket->clear_sum_us + frames / 2u) / frames) : 0u;
    s.confetti_us = frames
        ? (uint32_t)((bucket->confetti_sum_us + frames / 2u) / frames) : 0u;
    s.pose_us = frames
        ? (uint32_t)((bucket->pose_sum_us + frames / 2u) / frames) : 0u;
    s.overlay_us = frames
        ? (uint32_t)((bucket->overlay_sum_us + frames / 2u) / frames) : 0u;
    s.scrim_us = frames
        ? (uint32_t)((bucket->scrim_sum_us + frames / 2u) / frames) : 0u;
    s.tap_us = frames
        ? (uint32_t)((bucket->tap_sum_us + frames / 2u) / frames) : 0u;
    s.vig_us = frames
        ? (uint32_t)((bucket->vig_sum_us + frames / 2u) / frames) : 0u;
    s.dark_us = frames
        ? (uint32_t)((bucket->dark_sum_us + frames / 2u) / frames) : 0u;
    s.finish_prep_us = frames
        ? (uint32_t)((bucket->finish_prep_sum_us + frames / 2u) / frames) : 0u;
    s.finish_merge_us = frames
        ? (uint32_t)((bucket->finish_merge_sum_us + frames / 2u) / frames) : 0u;
    s.finish_prim_us = frames
        ? (uint32_t)((bucket->finish_prim_sum_us + frames / 2u) / frames) : 0u;
    s.prim_us = frames
        ? (uint32_t)((bucket->prim_sum_us + frames / 2u) / frames) : 0u;
    s.sway_fuse_us = frames
        ? (uint32_t)((bucket->sway_fuse_sum_us + frames / 2u) / frames) : 0u;
    s.sway_plain_us = frames
        ? (uint32_t)((bucket->sway_plain_sum_us + frames / 2u) / frames) : 0u;
    s.sway_sheen_us = frames
        ? (uint32_t)((bucket->sway_sheen_sum_us + frames / 2u) / frames) : 0u;
    s.sway_glint_zero = frames
        ? (uint32_t)((bucket->sway_glint_zero_sum + frames / 2u) / frames) : 0u;
    s.sway_glint_tab = frames
        ? (uint32_t)((bucket->sway_glint_tab_sum + frames / 2u) / frames) : 0u;
    s.sway_glint_rare = frames
        ? (uint32_t)((bucket->sway_glint_rare_sum + frames / 2u) / frames) : 0u;
    s.sway_glint_noop = frames
        ? (uint32_t)((bucket->sway_glint_noop_sum + frames / 2u) / frames) : 0u;
    s.sway_main_us = frames
        ? (uint32_t)((bucket->sway_main_sum_us + frames / 2u) / frames) : 0u;
    s.sway_helper_us = frames
        ? (uint32_t)((bucket->sway_helper_sum_us + frames / 2u) / frames) : 0u;
    s.sway_wait_us = frames
        ? (uint32_t)((bucket->sway_wait_sum_us + frames / 2u) / frames) : 0u;
    s.sway_msync_us = frames
        ? (uint32_t)((bucket->sway_msync_sum_us + frames / 2u) / frames) : 0u;
    return s;
}

static void perf_push_summary(const char *label, const flower_perf_bucket_t *bucket)
{
    if (!bucket->frames) return;
    if (s_perf.summary_count >= FLOWER_PERF_MAX_SUMMARIES) {
        memmove(&s_perf.summaries[0], &s_perf.summaries[1],
                (FLOWER_PERF_MAX_SUMMARIES - 1u) * sizeof(s_perf.summaries[0]));
        s_perf.summary_count = FLOWER_PERF_MAX_SUMMARIES - 1u;
    }
    s_perf.summaries[s_perf.summary_count++] = perf_summarize(bucket, label);
}

static void perf_emit_summary(const flower_perf_summary_t *s)
{
    ESP_LOGI(FLOWER_PERF_LOG_TAG,
             "flower_perf phase=%s frames=%lu render_avg_us=%lu render_p95_us=%lu "
             "render_max_us=%lu frame_gap_max_us=%lu slow_frames=%lu draws_avg=%lu "
             "px_avg=%lu fallback=%lu wall_ms=%lu design_ms=%lu "
             "prerender=%lu decode_us=%lu copy_us=%lu level_us=%lu tick_us=%lu "
             "sheen_us=%lu finish_us=%lu clear_us=%lu confetti_us=%lu pose_us=%lu "
             "overlay_us=%lu scrim_us=%lu tap_us=%lu vig_us=%lu dark_us=%lu "
             "finish_prep_us=%lu finish_merge_us=%lu finish_prim_us=%lu prim_us=%lu "
             "sway_fuse_us=%lu sway_plain_us=%lu sway_sheen_us=%lu "
             "sway_glint_zero=%lu sway_glint_tab=%lu sway_glint_rare=%lu "
             "sway_glint_noop=%lu "
             "sway_main_us=%lu sway_helper_us=%lu sway_wait_us=%lu "
             "sway_msync_us=%lu",
             s->label, (unsigned long)s->frames, (unsigned long)s->render_avg_us,
             (unsigned long)s->render_p95_us, (unsigned long)s->render_max_us,
             (unsigned long)s->frame_gap_max_us, (unsigned long)s->slow_frames,
             (unsigned long)s->draws_avg, (unsigned long)s->px_avg,
             (unsigned long)s->fallback, (unsigned long)s->wall_ms,
             (unsigned long)s->design_ms, (unsigned long)s->prerender,
             (unsigned long)s->decode_us, (unsigned long)s->copy_us,
             (unsigned long)s->level_us, (unsigned long)s->tick_us,
             (unsigned long)s->sheen_us, (unsigned long)s->finish_us,
             (unsigned long)s->clear_us, (unsigned long)s->confetti_us,
             (unsigned long)s->pose_us, (unsigned long)s->overlay_us,
             (unsigned long)s->scrim_us, (unsigned long)s->tap_us,
             (unsigned long)s->vig_us, (unsigned long)s->dark_us,
             (unsigned long)s->finish_prep_us, (unsigned long)s->finish_merge_us,
             (unsigned long)s->finish_prim_us, (unsigned long)s->prim_us,
             (unsigned long)s->sway_fuse_us,
             (unsigned long)s->sway_plain_us, (unsigned long)s->sway_sheen_us,
             (unsigned long)s->sway_glint_zero, (unsigned long)s->sway_glint_tab,
             (unsigned long)s->sway_glint_rare, (unsigned long)s->sway_glint_noop,
             (unsigned long)s->sway_main_us, (unsigned long)s->sway_helper_us,
             (unsigned long)s->sway_wait_us,
             (unsigned long)s->sway_msync_us);
}

void flower_perf_init(void)
{
    memset(&s_perf, 0, sizeof(s_perf));
    s_perf.cur_phase = -1;
    s_perf.armed = false;
}

void flower_perf_set_armed(bool armed)
{
    s_perf.armed = armed;
}

bool flower_perf_armed(void)
{
    return s_perf.armed;
}

void flower_perf_reset(void)
{
    memset(&s_perf, 0, sizeof(s_perf));
    s_perf.cur_phase = -1;
}

void flower_perf_emit_now(void)
{
    flower_perf_state_t *p = &s_perf;
    for (uint32_t i = 0; i < p->summary_count; ++i) {
        perf_emit_summary(&p->summaries[i]);
    }
    if (p->cur_phase == (int)APP_PHASE_REST && p->rest_window.frames) {
        const flower_perf_summary_t s = perf_summarize(&p->rest_window, "rest");
        perf_emit_summary(&s);
    }
    if (p->cur_phase >= 0 && p->cur_phase < (int)FLOWER_PERF_PHASE_COUNT &&
        p->phase.frames) {
        const flower_perf_summary_t s =
            perf_summarize(&p->phase, s_perf_phase_labels[p->cur_phase]);
        perf_emit_summary(&s);
    }
    if (p->all.frames) {
        const flower_perf_summary_t s = perf_summarize(&p->all, "all");
        perf_emit_summary(&s);
    }
    /* Dump clears every buffered summary and open bucket (armed is unchanged). */
    p->summary_count = 0;
    p->rest_window_count = 0;
    memset(&p->phase, 0, sizeof(p->phase));
    memset(&p->all, 0, sizeof(p->all));
    memset(&p->rest_window, 0, sizeof(p->rest_window));
    p->cur_phase = -1;
    p->last_entry_us = 0;
    p->last_paused = false;
    p->phase_periodic_us = 0;
    p->saw_active = false;
}

static void flower_perf_record_update(uint64_t duration_us)
{
    if (!s_perf.armed) return;
    s_perf.update_count++;
    s_perf.update_sum_us += duration_us;
    if (duration_us > s_perf.update_max_us) {
        s_perf.update_max_us = duration_us > UINT32_MAX ? UINT32_MAX
                                                        : (uint32_t)duration_us;
    }
}

static void flower_perf_record(uint64_t entry_us, uint64_t end_us,
                               const app_game_snapshot_t *snap,
                               const render_fast_stats_t *fs)
{
    flower_perf_state_t *p = &s_perf;
    if (!p->armed) return;
    const int pid = perf_phase_index(snap->phase);
    const uint32_t render_us = end_us >= entry_us
        ? (end_us - entry_us > UINT32_MAX ? UINT32_MAX : (uint32_t)(end_us - entry_us))
        : 0u;
    uint32_t gap_us = 0;
    if (p->last_entry_us && entry_us >= p->last_entry_us) {
        const uint64_t gap = entry_us - p->last_entry_us;
        gap_us = gap > UINT32_MAX ? UINT32_MAX : (uint32_t)gap;
    }
    const bool prev_paused = p->last_paused;
    bool entered_off_from_active = false;
    bool entered_phase = false;
    if (p->cur_phase < 0) {
        memset(&p->phase, 0, sizeof(p->phase));
        p->cur_phase = pid;
        p->phase_periodic_us = entry_us;
        entered_phase = true;
    } else if (p->cur_phase != pid) {
        perf_push_summary(s_perf_phase_labels[p->cur_phase], &p->phase);
        const int prev = p->cur_phase;
        memset(&p->phase, 0, sizeof(p->phase));
        p->cur_phase = pid;
        p->phase_periodic_us = entry_us;
        entered_phase = true;
        if (pid == (int)APP_PHASE_OFF && prev != (int)APP_PHASE_OFF && p->saw_active) {
            entered_off_from_active = true;
        }
    }
    if (entered_phase) {
        memset(&p->rest_window, 0, sizeof(p->rest_window));
        p->rest_window_count = 0;
    }
    if (pid != (int)APP_PHASE_OFF) p->saw_active = true;

    const bool add_phase_wall = p->phase.frames > 0 && !prev_paused && !snap->paused;
    const bool add_all_wall = p->all.frames > 0 && !prev_paused && !snap->paused;
    const bool add_window_wall =
        p->rest_window.frames > 0 && !prev_paused && !snap->paused;
    perf_bucket_add(&p->phase, render_us, gap_us, add_phase_wall, snap->design_t, fs);
    perf_bucket_add(&p->all, render_us, gap_us, add_all_wall, snap->design_t, fs);
    if (pid == (int)APP_PHASE_REST) {
        perf_bucket_add(&p->rest_window, render_us, gap_us, add_window_wall,
                        snap->design_t, fs);
    }

    if (entered_off_from_active) {
        perf_push_summary("all", &p->all);
        memset(&p->all, 0, sizeof(p->all));
        p->saw_active = false;
        /* The active cycle ended; go silent until another bench command arms. */
        p->armed = false;
    }
    if (pid == (int)APP_PHASE_REST && !snap->paused &&
        entry_us >= p->phase_periodic_us + FLOWER_PERF_REST_INTERVAL_US) {
        if (p->rest_window_count < FLOWER_PERF_MAX_REST_WINDOWS &&
            p->rest_window.frames) {
            perf_push_summary("rest", &p->rest_window);
            p->rest_window_count++;
        }
        memset(&p->rest_window, 0, sizeof(p->rest_window));
        p->phase_periodic_us = entry_us;
    }
    p->last_entry_us = entry_us;
    p->last_paused = snap->paused;
}
#endif

#if defined(FLOWER_BENCH_DEVICE) && defined(ESP_PLATFORM)
static bool flower_probe_bridge(app_game_handle_t game, void *user_ctx)
{
    host_state_t *state = user_ctx;
    return flower_probe_run(game, &state->render);
}
#endif

#if defined(ESP_PLATFORM)
static void flower_device_heavy_init(host_state_t *state)
{
    const uint64_t now_us = (uint64_t)esp_timer_get_time();
    const uint64_t early_us =
        now_us >= state->boot_start_us ? now_us - state->boot_start_us : 0u;
    ESP_LOGI(FLOWER_PERF_LOG_TAG, "flower_boot early_ms=%lu",
             (unsigned long)((early_us + 500u) / 1000u));
#ifdef FLOWER_BENCH_DEVICE
    flower_bench_init();
    flower_bench_set_probe_handler(flower_probe_bridge, state);
#endif
    ESP_LOGI("flower", "flower_boot late_begin");
    const bool late_ok = render_assets_bake_late(&state->render);
    ESP_LOGI("flower", "flower_boot late_done");
    if (!late_ok) {
        ESP_LOGE(FLOWER_PERF_LOG_TAG, "flower_boot heavy_init_failed=1");
        state->heavy_init_failed = true;
        return;
    }
    flower_device_assets_info_t assets;
    flower_device_prerender_info_t prerender;
    render_fast_diag_t fast_diag;
    flower_device_assets_get_info(&assets);
    flower_device_prerender_get_info(&prerender);
    render_fast_get_diag(&state->render, &fast_diag);
    const uint64_t after_us = (uint64_t)esp_timer_get_time();
    const uint64_t elapsed_us =
        after_us >= state->boot_start_us ? after_us - state->boot_start_us : 0u;
    ESP_LOGI(FLOWER_PERF_LOG_TAG,
             "flower_fast ready rest=%u sway=%u post=%u steady=%u "
             "rest_ms=%lu sway_ms=%lu post_ms=%lu show_ms=%lu sheen_ms=%lu "
             "total_ms=%lu glint_states=%u vig_states=%u soft_states=%u "
             "scrim_states=%u sway_helper=%u",
             fast_diag.rest_ready ? 1u : 0u, fast_diag.sway_ready ? 1u : 0u,
             fast_diag.post_ready ? 1u : 0u, fast_diag.steady_ready ? 1u : 0u,
             (unsigned long)fast_diag.rest_ms, (unsigned long)fast_diag.sway_ms,
             (unsigned long)fast_diag.post_ms, (unsigned long)fast_diag.show_ms,
             (unsigned long)fast_diag.sheen_ms, (unsigned long)fast_diag.total_ms,
             (unsigned)fast_diag.glint_states, (unsigned)fast_diag.vig_states,
             (unsigned)fast_diag.soft_states, (unsigned)fast_diag.scrim_states,
             fast_diag.sway_helper ? 1u : 0u);
    ESP_LOGI(FLOWER_PERF_LOG_TAG,
             "flower_fast mem post=%lu/%lu>%lu/%lu rest=%lu/%lu>%lu/%lu "
             "sway=%lu/%lu>%lu/%lu show=%lu/%lu>%lu/%lu post_mode=%u "
             "post_fail=%u spiram_free=%lu spiram_largest=%lu internal_free=%lu "
             "sway_helper=%u",
             (unsigned long)fast_diag.bake_free_before[0],
             (unsigned long)fast_diag.bake_largest_before[0],
             (unsigned long)fast_diag.bake_free_after[0],
             (unsigned long)fast_diag.bake_largest_after[0],
             (unsigned long)fast_diag.bake_free_before[1],
             (unsigned long)fast_diag.bake_largest_before[1],
             (unsigned long)fast_diag.bake_free_after[1],
             (unsigned long)fast_diag.bake_largest_after[1],
             (unsigned long)fast_diag.bake_free_before[2],
             (unsigned long)fast_diag.bake_largest_before[2],
             (unsigned long)fast_diag.bake_free_after[2],
             (unsigned long)fast_diag.bake_largest_after[2],
             (unsigned long)fast_diag.bake_free_before[3],
             (unsigned long)fast_diag.bake_largest_before[3],
             (unsigned long)fast_diag.bake_free_after[3],
             (unsigned long)fast_diag.bake_largest_after[3],
             (unsigned)fast_diag.post_alloc_mode,
             (unsigned)fast_diag.post_fail_stage,
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             fast_diag.sway_helper ? 1u : 0u);
    ESP_LOGI(FLOWER_PERF_LOG_TAG,
             "flower_boot init_ms=%lu assets_inflate_ms=%lu assets_flash_bytes=%lu "
             "assets_psram_bytes=%lu prerender_ready=%u prerender_bytes=%lu "
             "prerender_frames=%lu prerender_max_frame_bytes=%lu "
             "free_spiram=%lu free_internal=%lu",
             (unsigned long)((elapsed_us + 500u) / 1000u),
             (unsigned long)(((uint64_t)assets.inflate_us + 500u) / 1000u),
             (unsigned long)assets.compressed_bytes,
             (unsigned long)assets.raw_bytes, (unsigned)prerender.ready,
             (unsigned long)prerender.asset_bytes,
             (unsigned long)prerender.frame_count,
             (unsigned long)prerender.max_frame_bytes,
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}
#endif

static int initialize(void *value, const char *asset_root)
{
    host_state_t *state = value;
#if defined(ESP_PLATFORM)
    state->boot_start_us = (uint64_t)esp_timer_get_time();
    flower_perf_init();
#endif
    const app_game_config_t config = {GAME_WIDTH, GAME_HEIGHT};
    if (app_game_create(&config, &state->game) != APP_GAME_OK) {
        return -1;
    }
    InitWindow(GAME_WIDTH, GAME_HEIGHT, GAME_NAME);
    SetTargetFPS(GAME_TICK_HZ);
#if defined(ESP_PLATFORM)
    if (!render_assets_init_early(&state->render, asset_root)) {
        app_game_destroy(&state->game);
        return -1;
    }
    render_fast_prepare_sway_petals(&state->render, state->game);
    (void)app_game_gesture_shake(state->game);
    state->heavy_init_pending = true;
    state->boot_intro_active = true;
    const uint64_t now_us = (uint64_t)esp_timer_get_time();
    const uint64_t early_init_us =
        now_us >= state->boot_start_us ? now_us - state->boot_start_us : 0u;
    ESP_LOGI(FLOWER_PERF_LOG_TAG,
             "flower_boot early_init_ms=%lu free_internal=%lu "
             "largest_internal=%lu free_spiram=%lu rtc_free=%lu",
             (unsigned long)((early_init_us + 500u) / 1000u),
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_RTCRAM));
#else
    if (!render_assets_init(&state->render, asset_root)) {
        app_game_destroy(&state->game);
        return -1;
    }
    render_fast_prepare_sway_petals(&state->render, state->game);
#ifdef FLOWER_BENCH_DEVICE
    flower_bench_init();
#if defined(ESP_PLATFORM)
    flower_bench_set_probe_handler(flower_probe_bridge, state);
#endif
#endif
#endif
    return 0;
}

static void shutdown(void *value)
{
    host_state_t *state = value;
#ifdef FLOWER_BENCH_DEVICE
    flower_bench_shutdown();
#endif
    render_assets_shutdown(&state->render);
    app_game_destroy(&state->game);
}

static void dispatch_action(host_state_t *state, int32_t code)
{
    switch (code) {
    case 0: /* left: A / ArrowLeft */
    case 1: /* right: D / ArrowRight */
    case 9: /* strafe_right: E */
    case HOST_ACTION_SWAY_LR:
        app_game_gesture_sway(state->game, APP_SWAY_LEFT_RIGHT);
        break;
    case 5: /* back: S / ArrowDown */
    case 7: /* sprint: Shift */
    case 8: /* strafe_left: Q */
    case HOST_ACTION_SWAY_UD:
        app_game_gesture_sway(state->game, APP_SWAY_UP_DOWN);
        break;
    case 2: /* jump: Space / W / ArrowUp */
    case 6: /* fire: F / Ctrl */
    case HOST_ACTION_SHAKE:
        app_game_gesture_shake(state->game);
        break;
    case HOST_ACTION_TAP:
        app_game_gesture_tap(state->game, HOST_TAP_X, HOST_TAP_Y);
        break;
    case GAME_ACTION_PAUSE:
        app_game_set_paused(state->game, !app_game_read(state->game).paused);
        break;
    case GAME_ACTION_RESET:
        app_game_reset(state->game);
        break;
    case APP_RENDER_COVERAGE_ACTION:
        state->render.coverage_mode = !state->render.coverage_mode;
        break;
    default:
        break;
    }
}

static void input(void *value, const raylib_lite_game_input_v1_t *event)
{
    host_state_t *state = value;
#if defined(ESP_PLATFORM)
    if (state->heavy_init_pending) {
        return;
    }
#endif
    if (!event) {
        return;
    }
    if (event->type == RAYLIB_LITE_GAME_INPUT_POINTER) {
        /* Single-touch panel: accept any track id (CST9217 bridge uses 0/1). */
        app_game_set_pointer(state->game, event->x, event->y, event->pressed);
    } else if (event->type == RAYLIB_LITE_GAME_INPUT_CONTROL) {
        switch (event->code) {
        case RAYLIB_LITE_GAME_CONTROL_PAUSE: app_game_set_paused(state->game, true); break;
        case RAYLIB_LITE_GAME_CONTROL_RESUME: app_game_set_paused(state->game, false); break;
        case RAYLIB_LITE_GAME_CONTROL_RESET: app_game_reset(state->game); break;
        default: break;
        }
    } else if (event->type == RAYLIB_LITE_GAME_INPUT_ACTION) {
        if (event->code < 0 || event->code >= HOST_ACTION_HELD_COUNT) {
            return;
        }
        bool was_held = state->held[event->code];
        state->held[event->code] = event->pressed;
        if (event->pressed && !was_held) {
            dispatch_action(state, event->code);
        }
    } else if (event->type == RAYLIB_LITE_GAME_INPUT_IMU) {
        app_game_imu_sample(state->game, event->value_x, event->value_y, event->value_z);
    }
}

static void update(void *value)
{
    host_state_t *state = value;
#if defined(ESP_PLATFORM)
    if (state->heavy_init_pending && state->boot_intro_active) {
        app_game_update(state->game);
        const float design_t = app_game_read(state->game).design_t;
        /* 81st 30 Hz tick after wake: 0.60 + 81/30 = 3.30 s (frame 80 shown). */
        if (design_t > 3.29f) {
            state->boot_intro_active = false;
            const uint64_t now_us = (uint64_t)esp_timer_get_time();
            const uint64_t intro_us =
                now_us >= state->boot_start_us ? now_us - state->boot_start_us : 0u;
            ESP_LOGI(FLOWER_PERF_LOG_TAG, "flower_boot boot_intro_done intro_ms=%lu",
                     (unsigned long)((intro_us + 500u) / 1000u));
            flower_device_heavy_init(state);
            state->heavy_init_pending = false;
        }
        return;
    }
    if (state->heavy_init_pending) {
        flower_device_heavy_init(state);
        state->heavy_init_pending = false;
    }
    if (state->heavy_init_failed) {
        return;
    }
    const bool perf_on = flower_perf_armed();
    const uint64_t start_us = perf_on ? (uint64_t)esp_timer_get_time() : 0u;
#endif
#ifdef FLOWER_BENCH_DEVICE
    if (flower_bench_step(state->game)) {
#if defined(ESP_PLATFORM)
        if (perf_on) {
            const uint64_t now_us = (uint64_t)esp_timer_get_time();
            flower_perf_record_update(now_us >= start_us ? now_us - start_us : 0u);
        }
#endif
        return;
    }
#endif
    app_game_update(state->game);
#if defined(ESP_PLATFORM)
    if (perf_on) {
        const uint64_t end_us = (uint64_t)esp_timer_get_time();
        flower_perf_record_update(end_us >= start_us ? end_us - start_us : 0u);
    }
#endif
}

static int render(void *value)
{
    host_state_t *state = value;
    if (!state->game) {
        return -1;
    }
#if defined(ESP_PLATFORM)
    if (state->heavy_init_failed) {
        return -1;
    }
    if (state->heavy_init_pending) {
        BeginDrawing();
        if (!raylib_lite_raylib_frame_available()) {
            EndDrawing();
            return 0;
        }
        if (state->boot_intro_active) {
            render_fast_begin_frame(&state->render);
            const app_game_snapshot_t snap = app_game_read(state->game);
            if (!flower_prerender_try_draw(&state->render, &snap)) {
                raylib_lite_raylib_clear_background(BLACK);
            }
        } else {
            raylib_lite_raylib_clear_background(BLACK);
        }
        EndDrawing();
        return 0;
    }
    const bool perf_on = flower_perf_armed();
    const uint64_t perf_entry_us = perf_on ? (uint64_t)esp_timer_get_time() : 0u;
#endif
    BeginDrawing();
    if (!raylib_lite_raylib_frame_available()) {
        EndDrawing();
        return 0;
    }
    render_fast_begin_frame(&state->render);
    const app_game_snapshot_t snap = app_game_read(state->game);
    if (state->render.coverage_mode) {
        /* Coverage verification keeps the Engine raster path bit-exact. */
        raylib_lite_raylib_clear_background(BLACK);
        render_draw_burst_layer(&state->render, state->game, &snap, false, false);
    } else {
        render_draw_frame(&state->render, state->game, &snap);
    }
    EndDrawing();
#if defined(ESP_PLATFORM)
    if (perf_on) {
        const uint64_t perf_end_us = (uint64_t)esp_timer_get_time();
        render_fast_stats_t perf_fs;
        render_fast_get_stats(&state->render, &perf_fs);
        flower_perf_record(perf_entry_us, perf_end_us, &snap, &perf_fs);
    }
#endif
    return 0;
}

static uint32_t state_hash(const void *value)
{
    const host_state_t *state = (const host_state_t *)value;
    const app_game_snapshot_t s = app_game_read(state->game);
    /* Hash named fields, avoiding platform-dependent struct padding. */
    uint32_t hash = s.tick;
    hash = hash * 31U + (uint32_t)s.pointer_x;
    hash = hash * 31U + (uint32_t)s.pointer_y;
    hash = hash * 31U + (uint32_t)s.pointer_down;
    hash = hash * 31U + (uint32_t)s.paused;
    hash = hash * 31U + (uint32_t)s.active;
    hash = hash * 31U + (uint32_t)s.phase;
    hash = hash * 31U + (uint32_t)lroundf(s.design_t * 1000.0f);
    hash = hash * 31U + (uint32_t)lroundf(s.hero_a * 10000.0f);
    hash = hash * 31U + (uint32_t)s.has_shake2;
    hash = hash * 31U + (uint32_t)s.scatter_done;
    hash = hash * 31U + (uint32_t)s.has_swayed;
    hash = hash * 31U + (uint32_t)lroundf(s.first_sway_t * 1000.0f);
    hash = hash * 31U + (uint32_t)s.has_tap;
    hash = hash * 31U + (uint32_t)lroundf(s.t_tap * 1000.0f);
    hash = hash * 31U + (uint32_t)s.tap_x;
    hash = hash * 31U + (uint32_t)s.tap_y;
    hash = hash * 31U + (uint32_t)lroundf(s.text_alpha * 10000.0f);
    return hash * 31U + (uint32_t)state->render.coverage_mode;
}

static int state_json(const void *value, char *output, size_t capacity)
{
    if (!output || !capacity) {
        return -1;
    }
    const host_state_t *state = (const host_state_t *)value;
    const app_game_snapshot_t s = app_game_read(state->game);
    const app_flower_info_t *info = app_game_flower_info(state->game);
    render_fast_stats_t fs;
    render_fast_get_stats(&state->render, &fs);
    int size = snprintf(
        output, capacity,
        "{\"phase\":\"%s\",\"tick\":%lu,\"pointer_x\":%ld,\"pointer_y\":%ld,"
        "\"pointer_down\":%s,\"paused\":%s,\"active\":%s,\"flower\":\"%s\","
        "\"design_t\":%.4f,\"hero_a\":%.4f,\"has_shake2\":%s,\"t_shake2\":%.4f,"
        "\"scatter_done\":%s,\"has_swayed\":%s,\"t_sway_ud\":%.4f,\"t_sway_lr\":%.4f,"
        "\"first_sway_t\":%.4f,\"sway_seq_end\":%.4f,\"has_tap\":%s,\"t_tap\":%.4f,"
        "\"tap_x\":%ld,\"tap_y\":%ld,\"text_alpha\":%.4f,\"coverage_mode\":%s,"
        "\"petals\":%lu,\"confetti\":%lu,"
        "\"draws\":%lu,\"scan_px\":%lu,\"opaque_px\":%lu,\"blend_px\":%lu,"
        "\"fullscreen_ops\":%lu,\"fullscreen_px\":%lu,\"fallback\":%lu,"
        "\"plates\":%lu,\"state_hash\":\"%08lx\"}",
        app_game_phase_name(s.phase), (unsigned long)s.tick, (long)s.pointer_x,
        (long)s.pointer_y, s.pointer_down ? "true" : "false", s.paused ? "true" : "false",
        s.active ? "true" : "false", info ? info->id : "", (double)s.design_t,
        (double)s.hero_a, s.has_shake2 ? "true" : "false", (double)s.t_shake2,
        s.scatter_done ? "true" : "false", s.has_swayed ? "true" : "false",
        (double)s.t_sway_ud, (double)s.t_sway_lr, (double)s.first_sway_t,
        (double)s.sway_seq_end, s.has_tap ? "true" : "false", (double)s.t_tap,
        (long)s.tap_x, (long)s.tap_y, (double)s.text_alpha,
        state->render.coverage_mode ? "true" : "false",
        (unsigned long)app_game_petal_count(state->game),
        (unsigned long)app_game_confetti_count(state->game),
        (unsigned long)fs.draws, (unsigned long)fs.scanned_px,
        (unsigned long)fs.opaque_px, (unsigned long)fs.blend_px,
        (unsigned long)fs.fullscreen_ops, (unsigned long)fs.fullscreen_px,
        (unsigned long)fs.fallback, (unsigned long)fs.plates,
        (unsigned long)state_hash(value));
    return size < 0 || (size_t)size >= capacity ? -1 : size;
}

static const raylib_lite_game_module_v1_t s_module = {
    .descriptor = {
        RAYLIB_LITE_GAME_MODULE_ABI_V1, GAME_NAME, GAME_NAME,
        GAME_WIDTH, GAME_HEIGHT, GAME_TICK_HZ, 1
    },
    .state_size = sizeof(host_state_t),
    .initialize = initialize, .shutdown = shutdown, .input = input,
    .update = update, .render = render,
    .state_hash = state_hash, .state_json = state_json,
};

const raylib_lite_game_module_v1_t *app_game_runtime_module(void)
{
    return &s_module;
}
