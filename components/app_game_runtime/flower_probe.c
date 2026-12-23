// SPDX-License-Identifier: Apache-2.0
/* Device-only microbenchmarks (Round 4b probe v2).
 *
 * Triggered by the bench RPC `probe` while the game loop is idle. Two groups:
 *  A. PPA capability/accuracy/timing: fill, SRM copy/scale/copy-to-fb, blend
 *     RGB565 (fixed alpha sweep, in-place, non-blocking, A8 fixed color) and
 *     ARGB8888 foreground (straight vs premultiplied, per-pixel alpha and
 *     PPA_ALPHA_SCALE ratios), compared against the exact Engine blend math.
 *  B. Candidate fast-kernel microbenchmarks with production-like data:
 *     row-span sheen, sparse glint+vignette state tables, fullscreen state
 *     overlay, uniform black fade, fixed-point pose kernels (identity, rotated
 *     -3deg sway pose, fused soft+glints+vignette) and row-span plate restore.
 *
 * Every item logs:
 *   flower_probe item=<name> iters=<n> avg_us=<n> max_us=<n> min_us=<n> ok=<0|1> max_err=<n>
 * plus one or more:
 *   flower_probe detail item=<name> <fields>
 * PPA formula differences are reported honestly as mismatches/max_err while
 * ok reflects whether the hardware operation itself completed correctly. */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "driver/ppa.h"
#include "esp_cache.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "raylib_lite_rgb565.h"
#include "soc/soc_caps.h"

#include "private/flower_probe.h"
#include "private/render_internal.h"
#include "private/render_fast.h"

#define PROBE_TAG "flower"
#define PROBE_W 480
#define PROBE_H 480
#define PROBE_PIXELS ((size_t)PROBE_W * (size_t)PROBE_H)
#define PROBE_FRAME_BYTES (PROBE_PIXELS * 2u)
#define PROBE_ITERS 24u
#define PROBE_ABLATE_ITERS 8u
#define PROBE_ALIGN 64u
#define PROBE_SAMPLE_COUNT 16u
#define PROBE_PPA_TIMEOUT_US 2000000u
/* PPA blend tests use the top 240 rows so three buffers stay inside the
 * post-Round-5 PSRAM headroom; SRM copy/scale and fill keep the full frame. */
#define PROBE_BLEND_H 120
#define PROBE_BLEND_PIXELS ((size_t)PROBE_W * (size_t)PROBE_BLEND_H)
#define PROBE_BLEND_BYTES (PROBE_BLEND_PIXELS * 2u)

#define PROBE_STATE_BYTES 128u
#define PROBE_STATE16_BYTES 256u
#define PROBE_STATE16_ENTRIES 128u
#define PROBE_SHEEN_STATES 36
#define PROBE_SPARSE_PIXELS 40000u
#define PROBE_FS_STATES 241
#define PROBE_SOFT_STATES 29
#define PROBE_GLINT_STATES 256
#define PROBE_VIG_STATES 129
#define PROBE_POSE_SRC 480
#define PROBE_RESTORE_SPANS 90
#define PROBE_RESTORE_SPAN_PX 555
#define PROBE_RESTORE_TOTAL (PROBE_RESTORE_SPANS * PROBE_RESTORE_SPAN_PX)

#define PROBE_SEED_SHEEN 0x51ee1u
#define PROBE_SEED_GLINT 0x61017u
#define PROBE_SEED_VIG 0x71a2u
#define PROBE_SEED_FS 0x8f00du
#define PROBE_SEED_SOFT 0x9011u
#define PROBE_SEED_BLEND 0x2468u
#define PROBE_SEED_TARGET 0x1357u

typedef struct {
    uint32_t iters;
    uint32_t min_us;
    uint32_t max_us;
    uint64_t sum_us;
} probe_timing_t;

static volatile uint32_t s_ppa_done;

static inline uint64_t probe_now_us(void)
{
    return (uint64_t)esp_timer_get_time();
}

static void probe_timing_init(probe_timing_t *t)
{
    memset(t, 0, sizeof(*t));
    t->min_us = UINT32_MAX;
}

static void probe_timing_add(probe_timing_t *t, uint64_t start, uint64_t end)
{
    uint64_t delta = end >= start ? end - start : 0;
    if (delta > UINT32_MAX) delta = UINT32_MAX;
    const uint32_t us = (uint32_t)delta;
    if (us < t->min_us) t->min_us = us;
    if (us > t->max_us) t->max_us = us;
    t->sum_us += us;
    t->iters++;
}

static uint32_t probe_avg_us(const probe_timing_t *t)
{
    return t->iters ? (uint32_t)((t->sum_us + t->iters / 2u) / t->iters) : 0u;
}

static void probe_log_item(const char *item, const probe_timing_t *t, bool ok,
                           unsigned max_err)
{
    ESP_LOGI(PROBE_TAG,
             "flower_probe item=%s iters=%lu avg_us=%lu max_us=%lu min_us=%lu ok=%d max_err=%u",
             item, (unsigned long)t->iters, (unsigned long)probe_avg_us(t),
             (unsigned long)(t->iters ? t->max_us : 0u),
             (unsigned long)(t->iters ? t->min_us : 0u), ok ? 1 : 0, max_err);
}

static void probe_fail_item(const char *item)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    probe_log_item(item, &timing, false, 0);
}

static uint8_t *probe_alloc(size_t bytes)
{
    const size_t aligned = (bytes + PROBE_ALIGN - 1u) & ~(size_t)(PROBE_ALIGN - 1u);
    return (uint8_t *)heap_caps_aligned_alloc(
        PROBE_ALIGN, aligned, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT | MALLOC_CAP_DMA);
}

static void probe_cache_invalidate(void *ptr, size_t bytes)
{
    if (ptr && bytes) {
        (void)esp_cache_msync(ptr, bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    }
}

static inline uint16_t probe_pattern565_at(size_t i, uint32_t seed)
{
    const uint32_t x = (uint32_t)i * 1664525u + seed * 977u;
    return (uint16_t)(x ^ (x >> 16));
}

static void probe_pattern565(uint16_t *p, size_t n, uint32_t seed)
{
    for (size_t i = 0; i < n; ++i) {
        p[i] = probe_pattern565_at(i, seed);
    }
}

static void probe_pattern8(uint8_t *p, size_t n, uint32_t seed)
{
    for (size_t i = 0; i < n; ++i) {
        p[i] = (uint8_t)((i * 37u + seed) & 0xffu);
    }
}

static inline unsigned probe_expand5(unsigned c)
{
    return (c << 3) | (c >> 2);
}

static inline unsigned probe_expand6(unsigned c)
{
    return (c << 2) | (c >> 4);
}

static inline void probe_unpack565(uint16_t p, unsigned *r, unsigned *g, unsigned *b)
{
    *r = probe_expand5((p >> 11) & 31u);
    *g = probe_expand6((p >> 5) & 63u);
    *b = probe_expand5(p & 31u);
}

static inline uint16_t probe_pack565(unsigned r, unsigned g, unsigned b)
{
    if (r > 255u) r = 255u;
    if (g > 255u) g = 255u;
    if (b > 255u) b = 255u;
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static inline uint16_t probe_lerp565(uint16_t bg, uint16_t fg, unsigned alpha)
{
    unsigned br, bgc, bb, fr, fgc, fb;
    probe_unpack565(bg, &br, &bgc, &bb);
    probe_unpack565(fg, &fr, &fgc, &fb);
    const unsigned inv = 255u - alpha;
    const unsigned r = (br * inv + fr * alpha + 127u) / 255u;
    const unsigned g = (bgc * inv + fgc * alpha + 127u) / 255u;
    const unsigned b = (bb * inv + fb * alpha + 127u) / 255u;
    return probe_pack565(r, g, b);
}

static inline uint16_t probe_lerp_fix565(uint16_t bg, unsigned fr, unsigned fgc,
                                         unsigned fb, unsigned alpha)
{
    unsigned br, bgc, bb;
    probe_unpack565(bg, &br, &bgc, &bb);
    const unsigned inv = 255u - alpha;
    const unsigned r = (br * inv + fr * alpha + 127u) / 255u;
    const unsigned g = (bgc * inv + fgc * alpha + 127u) / 255u;
    const unsigned b = (bb * inv + fb * alpha + 127u) / 255u;
    return probe_pack565(r, g, b);
}

static unsigned probe_diff565(uint16_t a, uint16_t b, bool *different)
{
    if (a == b) return 0u;
    if (different) *different = true;
    unsigned ar, ag, ab, br, bg, bb;
    probe_unpack565(a, &ar, &ag, &ab);
    probe_unpack565(b, &br, &bg, &bb);
    unsigned d = ar > br ? ar - br : br - ar;
    unsigned dg = ag > bg ? ag - bg : bg - ag;
    unsigned db = ab > bb ? ab - bb : bb - ab;
    if (dg > d) d = dg;
    if (db > d) d = db;
    return d;
}

/* ---------------- exact Engine / state-table math ---------------- */

static inline unsigned probe_div65025(uint32_t x)
{
    return (unsigned)(((uint64_t)x * 16909061ULL) >> 40);
}

static inline uint32_t probe_pack_overlay(uint16_t src, unsigned raw_a)
{
    unsigned sr, sg, sb;
    probe_unpack565(src, &sr, &sg, &sb);
    return sr | (sg << 8) | (sb << 16) | ((raw_a & 0xffu) << 24);
}

/* Same arithmetic as Engine rf_overlay_blend_white / rf_texture_blend(white). */
static inline uint16_t probe_overlay_blend_white(uint16_t dst, uint32_t packed, unsigned ta)
{
    const unsigned raw_a = packed >> 24;
    if (!raw_a) return dst;
    const unsigned a = raw_a * ta;
    const unsigned inverse = 65025u - a;
    const unsigned sr = packed & 0xffu, sg = (packed >> 8) & 0xffu,
                   sb = (packed >> 16) & 0xffu;
    unsigned dr, dg, db;
    probe_unpack565(dst, &dr, &dg, &db);
    const unsigned r = probe_div65025(sr * a + dr * inverse);
    const unsigned g = probe_div65025(sg * a + dg * inverse);
    const unsigned b = probe_div65025(sb * a + db * inverse);
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static void probe_fill_state_table(uint8_t *tab, uint32_t packed, unsigned ta)
{
    const unsigned raw_a = packed >> 24;
    const unsigned a = raw_a * ta;
    const unsigned inverse = 65025u - a;
    const unsigned sr = packed & 0xffu, sg = (packed >> 8) & 0xffu,
                   sb = (packed >> 16) & 0xffu;
    const unsigned sa = sr * a, sg_a = sg * a, sb_a = sb * a;
    for (unsigned d = 0; d < 32u; ++d) {
        const unsigned d8 = (d << 3) | (d >> 2);
        const uint32_t v = sa + d8 * inverse;
        tab[d] = (uint8_t)(((uint64_t)v * 16909061ULL) >> 43);
    }
    for (unsigned d = 0; d < 64u; ++d) {
        const unsigned d8 = (d << 2) | (d >> 4);
        const uint32_t v = sg_a + d8 * inverse;
        tab[32u + d] = (uint8_t)(((uint64_t)v * 16909061ULL) >> 42);
    }
    for (unsigned d = 0; d < 32u; ++d) {
        const unsigned d8 = (d << 3) | (d >> 2);
        const uint32_t v = sb_a + d8 * inverse;
        tab[96u + d] = (uint8_t)(((uint64_t)v * 16909061ULL) >> 43);
    }
}

static void probe_fill_state_table16(uint16_t *tab, uint32_t packed, unsigned ta)
{
    const unsigned raw_a = packed >> 24;
    const unsigned a = raw_a * ta;
    const unsigned inverse = 65025u - a;
    const unsigned sr = packed & 0xffu, sg = (packed >> 8) & 0xffu,
                   sb = (packed >> 16) & 0xffu;
    const unsigned sa = sr * a, sg_a = sg * a, sb_a = sb * a;
    for (unsigned d = 0; d < 32u; ++d) {
        const unsigned d8 = (d << 3) | (d >> 2);
        const uint32_t v = sa + d8 * inverse;
        tab[d] = (uint16_t)((((uint64_t)v * 16909061ULL) >> 43) << 11);
    }
    for (unsigned d = 0; d < 64u; ++d) {
        const unsigned d8 = (d << 2) | (d >> 4);
        const uint32_t v = sg_a + d8 * inverse;
        tab[32u + d] = (uint16_t)((((uint64_t)v * 16909061ULL) >> 42) << 5);
    }
    for (unsigned d = 0; d < 32u; ++d) {
        const unsigned d8 = (d << 3) | (d >> 2);
        const uint32_t v = sb_a + d8 * inverse;
        tab[96u + d] = (uint16_t)(((uint64_t)v * 16909061ULL) >> 43);
    }
}

static inline uint16_t probe_state_blend_px(uint16_t dst, const uint8_t *tab)
{
    return (uint16_t)(((unsigned)tab[dst >> 11] << 11) |
                      ((unsigned)tab[32u + ((dst >> 5) & 63u)] << 5) |
                      (unsigned)tab[96u + (dst & 31u)]);
}

static inline void probe_state_blend_pair32(uint16_t *p, const uint8_t *tab)
{
    uint32_t d;
    memcpy(&d, p, sizeof(d));
    const uint16_t o0 = probe_state_blend_px((uint16_t)d, tab);
    const uint16_t o1 = probe_state_blend_px((uint16_t)(d >> 16), tab);
    const uint32_t o = (uint32_t)o0 | ((uint32_t)o1 << 16);
    memcpy(p, &o, sizeof(o));
}

static inline uint16_t probe_state_blend_px16(uint16_t dst, const uint16_t *tab)
{
    return (uint16_t)((unsigned)tab[dst >> 11] |
                      (unsigned)tab[32u + ((dst >> 5) & 63u)] |
                      (unsigned)tab[96u + (dst & 31u)]);
}

static inline void probe_state_blend_pair32_16(uint16_t *p, const uint16_t *tab)
{
    uint32_t d;
    memcpy(&d, p, sizeof(d));
    const uint16_t o0 = probe_state_blend_px16((uint16_t)d, tab);
    const uint16_t o1 = probe_state_blend_px16((uint16_t)(d >> 16), tab);
    const uint32_t o = (uint32_t)o0 | ((uint32_t)o1 << 16);
    memcpy(p, &o, sizeof(o));
}

/* Deterministic packed state (expanded RGB + raw alpha); s==0 can be the
 * transparent identity state (raw alpha 0). */
static inline uint32_t probe_state_packed(unsigned s, uint32_t seed, bool zero0)
{
    if (zero0 && s == 0u) return 0u;
    const uint16_t c = probe_pattern565_at((size_t)s * 131u + 7u, seed);
    unsigned r, g, b;
    probe_unpack565(c, &r, &g, &b);
    const unsigned a = 1u + (((s * 37u + 11u + seed) % 255u));
    return r | (g << 8) | (b << 16) | (a << 24);
}

static uint8_t *probe_try_tables_info(size_t bytes, bool *internal)
{
    uint8_t *p = (uint8_t *)heap_caps_malloc(bytes,
                                             MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (internal) *internal = p != NULL;
    if (!p) p = (uint8_t *)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p;
}

static uint8_t *probe_try_tables(size_t bytes)
{
    return probe_try_tables_info(bytes, NULL);
}

/* Synthetic probe state tables prefer internal SRAM (hot lookups); under
 * tight internal heap they shrink in powers of two down to min_states so the
 * kernel timing still exercises internal tables instead of silently falling
 * back to PSRAM. Returns the chosen state count in states_out. */
static uint8_t *probe_build_state_tables_fit(int max_states, int min_states,
                                             uint32_t seed, unsigned ta, bool zero0,
                                             bool *internal, int *states_out)
{
    int n = max_states;
    while (n >= min_states) {
        /* Request DMA-capable internal DRAM: plain MALLOC_CAP_INTERNAL can
         * fall back to LP/RTC RAM on esp32s31, whose slow access dominates
         * random state-table lookups (~20x slower). */
        uint8_t *tab = (uint8_t *)heap_caps_malloc(
            (size_t)n * PROBE_STATE_BYTES,
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_DMA);
        if (tab) {
            for (int s = 0; s < n; ++s) {
                probe_fill_state_table(tab + (size_t)s * PROBE_STATE_BYTES,
                                       probe_state_packed((unsigned)s, seed, zero0), ta);
            }
            if (internal) *internal = true;
            if (states_out) *states_out = n;
            return tab;
        }
        if (n == min_states) break;
        n /= 2;
        if (n < min_states) n = min_states;
    }
    n = max_states;
    uint8_t *tab = (uint8_t *)heap_caps_malloc(
        (size_t)n * PROBE_STATE_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!tab) return NULL;
    for (int s = 0; s < n; ++s) {
        probe_fill_state_table(tab + (size_t)s * PROBE_STATE_BYTES,
                               probe_state_packed((unsigned)s, seed, zero0), ta);
    }
    if (internal) *internal = false;
    if (states_out) *states_out = n;
    return tab;
}

/* Pre-shifted 256-byte uint16 state tables, matching the production vig/soft
 * table16 format. DMA-capable internal DRAM only (never LP/RTC RAM); under
 * pressure the state count halves down before falling back to PSRAM. */
static uint16_t *probe_build_state_tables16_fit(int max_states, int min_states,
                                                uint32_t seed, unsigned ta, bool zero0,
                                                bool *internal, int *states_out)
{
    int n = max_states;
    while (n >= min_states) {
        uint16_t *tab = (uint16_t *)heap_caps_malloc(
            (size_t)n * PROBE_STATE16_BYTES,
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_DMA);
        if (tab) {
            for (int s = 0; s < n; ++s) {
                probe_fill_state_table16(
                    tab + (size_t)s * PROBE_STATE16_ENTRIES,
                    probe_state_packed((unsigned)s, seed, zero0), ta);
            }
            if (internal) *internal = true;
            if (states_out) *states_out = n;
            return tab;
        }
        if (n == min_states) break;
        n /= 2;
        if (n < min_states) n = min_states;
    }
    n = max_states;
    uint16_t *tab = (uint16_t *)heap_caps_malloc(
        (size_t)n * PROBE_STATE16_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!tab) return NULL;
    for (int s = 0; s < n; ++s) {
        probe_fill_state_table16(tab + (size_t)s * PROBE_STATE16_ENTRIES,
                                 probe_state_packed((unsigned)s, seed, zero0), ta);
    }
    if (internal) *internal = false;
    if (states_out) *states_out = n;
    return tab;
}

/* Engine primitive rectangle blend (black source, alpha a). Mirrors
 * render_fast.c rf_prim_blend for color=(0,0,0,a). */
static inline uint16_t probe_prim_blend_black(uint16_t old, unsigned alpha)
{
    const unsigned inverse = 255u - alpha;
    uint32_t rb = (((old & 0xf800u) << 8) | ((old & 31u) << 3)) * inverse;
    rb = (rb + 0x00010001u + ((rb >> 8) & 0x00ff00ffu)) >> 8;
    unsigned g = (((old >> 5) & 63u) << 2) * inverse;
    g = (g + 1u + (g >> 8)) >> 8;
    return (uint16_t)(((rb & 0x00f80000u) >> 8) | ((g & 0xfcu) << 3) | ((rb & 0xf8u) >> 3));
}

static const int s_probe_samples[PROBE_SAMPLE_COUNT][2] = {
    {240, 240}, {200, 200}, {280, 280}, {160, 240}, {320, 240}, {240, 160},
    {240, 320}, {100, 100}, {380, 380}, {120, 360}, {360, 120}, {60, 240},
    {420, 240}, {240, 60}, {240, 420}, {30, 30},
};

/* ---------------- 1/2: Engine RGB565 PIE fill/copy ---------------- */

static void probe_pie_kernels(bool *all_ok)
{
    probe_timing_t timing;
    uint16_t *dst = (uint16_t *)probe_alloc(PROBE_FRAME_BYTES);
    if (!dst) {
        probe_fail_item("pie_fill");
        *all_ok = false;
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=pie_fill alloc_failed");
        return;
    }
    const uint16_t color = 0xf81f;
    probe_pattern565(dst, PROBE_PIXELS, 0x1234u);
    probe_timing_init(&timing);
    for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
        const uint64_t t0 = probe_now_us();
        raylib_lite_rgb565_fill(dst, color, PROBE_PIXELS);
        probe_timing_add(&timing, t0, probe_now_us());
    }
    size_t mismatches = 0;
    for (size_t i = 0; i < PROBE_PIXELS; ++i) {
        if (dst[i] != color) mismatches++;
    }
    const bool ok = mismatches == 0;
    if (!ok) *all_ok = false;
    probe_log_item("pie_fill", &timing, ok, mismatches ? 1u : 0u);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=pie_fill align64=%d bytes=%lu mismatches=%lu",
             ((uintptr_t)dst & (PROBE_ALIGN - 1u)) == 0u, (unsigned long)PROBE_FRAME_BYTES,
             (unsigned long)mismatches);
    heap_caps_free(dst);

    const size_t copy_pixels = PROBE_PIXELS / 2u;
    const size_t copy_bytes = copy_pixels * sizeof(uint16_t);
    uint16_t *block = (uint16_t *)probe_alloc(PROBE_FRAME_BYTES);
    uint16_t *src = block;
    dst = block ? (uint16_t *)((uint8_t *)block + copy_bytes) : NULL;
    if (!block) {
        probe_fail_item("pie_copy");
        *all_ok = false;
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=pie_copy alloc_failed");
        return;
    }
    probe_pattern565(src, copy_pixels, 0x5678u);
    memset(dst, 0, copy_bytes);
    probe_timing_init(&timing);
    for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
        const uint64_t t0 = probe_now_us();
        raylib_lite_rgb565_copy(dst, src, copy_pixels);
        probe_timing_add(&timing, t0, probe_now_us());
    }
    mismatches = 0;
    for (size_t i = 0; i < copy_pixels; ++i) {
        if (dst[i] != src[i]) mismatches++;
    }
    const bool copy_ok = mismatches == 0;
    if (!copy_ok) *all_ok = false;
    probe_log_item("pie_copy", &timing, copy_ok, mismatches ? 1u : 0u);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=pie_copy align64_src=%d align64_dst=%d "
             "bytes=%lu pixels=%lu mismatches=%lu",
             ((uintptr_t)src & (PROBE_ALIGN - 1u)) == 0u,
             ((uintptr_t)dst & (PROBE_ALIGN - 1u)) == 0u,
             (unsigned long)copy_bytes, (unsigned long)copy_pixels,
             (unsigned long)mismatches);
    heap_caps_free(block);
}

/* ---------------- 3: PPA fill / SRM / blend ---------------- */

static bool probe_ppa_done_cb(ppa_client_handle_t client, ppa_event_data_t *event,
                              void *user_data)
{
    (void)client;
    (void)event;
    (void)user_data;
    s_ppa_done = 1u;
    return false;
}

static void probe_ppa_fill_cfg(ppa_fill_oper_config_t *cfg, void *out,
                               uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->out.buffer = out;
    cfg->out.buffer_size = (uint32_t)PROBE_FRAME_BYTES;
    cfg->out.pic_w = PROBE_W;
    cfg->out.pic_h = PROBE_H;
    cfg->out.block_offset_x = 0;
    cfg->out.block_offset_y = 0;
    cfg->out.fill_cm = PPA_FILL_COLOR_MODE_RGB565;
    cfg->fill_block_w = PROBE_W;
    cfg->fill_block_h = PROBE_H;
    cfg->fill_argb_color.a = a;
    cfg->fill_argb_color.r = r;
    cfg->fill_argb_color.g = g;
    cfg->fill_argb_color.b = b;
    cfg->mode = PPA_TRANS_MODE_BLOCKING;
}

static void probe_ppa_blend_cfg(ppa_blend_oper_config_t *cfg, const void *bg,
                                const void *fg, void *out,
                                ppa_blend_color_mode_t bg_cm,
                                ppa_blend_color_mode_t fg_cm,
                                ppa_blend_color_mode_t out_cm)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->in_bg.buffer = bg;
    cfg->in_bg.pic_w = PROBE_W;
    cfg->in_bg.pic_h = PROBE_H;
    cfg->in_bg.block_w = PROBE_W;
    cfg->in_bg.block_h = PROBE_H;
    cfg->in_bg.block_offset_x = 0;
    cfg->in_bg.block_offset_y = 0;
    cfg->in_bg.blend_cm = bg_cm;
    cfg->in_fg.buffer = fg;
    cfg->in_fg.pic_w = PROBE_W;
    cfg->in_fg.pic_h = PROBE_H;
    cfg->in_fg.block_w = PROBE_W;
    cfg->in_fg.block_h = PROBE_H;
    cfg->in_fg.block_offset_x = 0;
    cfg->in_fg.block_offset_y = 0;
    cfg->in_fg.blend_cm = fg_cm;
    cfg->out.buffer = out;
    cfg->out.buffer_size = (uint32_t)PROBE_FRAME_BYTES;
    cfg->out.pic_w = PROBE_W;
    cfg->out.pic_h = PROBE_H;
    cfg->out.block_offset_x = 0;
    cfg->out.block_offset_y = 0;
    cfg->out.blend_cm = out_cm;
    cfg->bg_alpha_update_mode = PPA_ALPHA_NO_CHANGE;
    cfg->fg_alpha_update_mode = PPA_ALPHA_FIX_VALUE;
    cfg->fg_alpha_fix_val = 128u;
    cfg->bg_ck_en = false;
    cfg->fg_ck_en = false;
    cfg->mode = PPA_TRANS_MODE_BLOCKING;
}

static void probe_ppa_blend_rows_cfg(ppa_blend_oper_config_t *cfg, int rows)
{
    cfg->in_bg.pic_h = (uint32_t)rows;
    cfg->in_bg.block_h = (uint32_t)rows;
    cfg->in_fg.pic_h = (uint32_t)rows;
    cfg->in_fg.block_h = (uint32_t)rows;
    cfg->out.pic_h = (uint32_t)rows;
    cfg->out.buffer_size = (uint32_t)PROBE_W * (uint32_t)rows * 2u;
}

static void probe_ppa_srm_cfg(ppa_srm_oper_config_t *cfg, const void *in,
                              uint32_t in_w, uint32_t in_h, void *out,
                              uint32_t out_pic_w, uint32_t out_pic_h,
                              uint32_t out_buf_size, float scale_x, float scale_y)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->in.buffer = in;
    cfg->in.pic_w = in_w;
    cfg->in.pic_h = in_h;
    cfg->in.block_w = in_w;
    cfg->in.block_h = in_h;
    cfg->in.block_offset_x = 0;
    cfg->in.block_offset_y = 0;
    cfg->in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    cfg->out.buffer = out;
    cfg->out.buffer_size = out_buf_size;
    cfg->out.pic_w = out_pic_w;
    cfg->out.pic_h = out_pic_h;
    cfg->out.block_offset_x = 0;
    cfg->out.block_offset_y = 0;
    cfg->out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    cfg->rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
    cfg->scale_x = scale_x;
    cfg->scale_y = scale_y;
    cfg->rgb_swap = false;
    cfg->byte_swap = false;
    cfg->alpha_update_mode = PPA_ALPHA_NO_CHANGE;
    cfg->mode = PPA_TRANS_MODE_BLOCKING;
}

typedef struct {
    size_t mism_engine;
    size_t mism_lerp;
    size_t changed;
    unsigned max_err_engine;
    unsigned max_err_lerp;
    unsigned n_samples;
    uint32_t sample_idx[2];
    uint16_t sample_bg[2];
    uint16_t sample_fg[2];
    uint16_t sample_out[2];
    uint16_t sample_eng[2];
    uint16_t sample_lerp[2];
} probe_rgb565_cmp_t;

static void probe_rgb565_sample_add(probe_rgb565_cmp_t *r, size_t idx, uint16_t bg,
                                    uint16_t fg, uint16_t out, uint16_t eng, uint16_t lerp)
{
    if (r->n_samples >= 2u) return;
    for (unsigned i = 0; i < r->n_samples; ++i) {
        if (r->sample_idx[i] == (uint32_t)idx) return;
    }
    const unsigned s = r->n_samples++;
    r->sample_idx[s] = (uint32_t)idx;
    r->sample_bg[s] = bg;
    r->sample_fg[s] = fg;
    r->sample_out[s] = out;
    r->sample_eng[s] = eng;
    r->sample_lerp[s] = lerp;
}

static void probe_eval_rgb565_blend_n(const uint16_t *bg, const uint16_t *fg,
                                      const uint16_t *out, size_t n_pixels,
                                      unsigned alpha, bool bg_inplace, uint32_t bg_seed,
                                      probe_rgb565_cmp_t *r)
{
    memset(r, 0, sizeof(*r));
    for (size_t i = 0; i < n_pixels; ++i) {
        const uint16_t b = bg_inplace ? probe_pattern565_at(i, bg_seed) : bg[i];
        const uint16_t f = fg[i];
        const uint16_t o = out[i];
        const uint16_t eng = probe_overlay_blend_white(b, probe_pack_overlay(f, 255u), alpha);
        const uint16_t lrp = probe_lerp565(b, f, alpha);
        if (o != eng) {
            r->mism_engine++;
            const unsigned d = probe_diff565(o, eng, NULL);
            if (d > r->max_err_engine) r->max_err_engine = d;
        }
        if (o != lrp) {
            r->mism_lerp++;
            const unsigned d = probe_diff565(o, lrp, NULL);
            if (d > r->max_err_lerp) r->max_err_lerp = d;
        }
        if (o != b) r->changed++;
        if (i == 0u || o != eng) probe_rgb565_sample_add(r, i, b, f, o, eng, lrp);
    }
}

static void probe_log_rgb565_samples(const char *item, const probe_rgb565_cmp_t *r,
                                     unsigned alpha)
{
    for (unsigned s = 0; s < r->n_samples; ++s) {
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=%s sample=%u idx=%lu bg=0x%04x fg=0x%04x "
                 "alpha=%u out=0x%04x exp_engine=0x%04x exp_lerp=0x%04x",
                 item, s, (unsigned long)r->sample_idx[s], (unsigned)r->sample_bg[s],
                 (unsigned)r->sample_fg[s], alpha, (unsigned)r->sample_out[s],
                 (unsigned)r->sample_eng[s], (unsigned)r->sample_lerp[s]);
    }
}

static void probe_ppa_copy_to_fb_item(ppa_client_handle_t srm_h, render_ctx_t *ctx,
                                      uint8_t *plate, bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    int fw = 0, fh = 0;
    size_t stride = 0;
    uint16_t *engine_fb = raylib_lite_raylib_get_framebuffer(&fw, &fh, &stride);
    const int engine_null = (engine_fb == NULL) ? 1 : 0;
    uint16_t *fb = NULL;
    size_t fstride = 0;
    const char *src = "none";
    if (engine_fb && fw == PROBE_W && fh == PROBE_H && stride == PROBE_W) {
        fb = engine_fb;
        fstride = stride;
        src = "raylib_get_framebuffer";
    } else if (ctx && render_fast_get_frame_target(ctx, &fb, &fstride) &&
               fstride == PROBE_W) {
        src = "render_fast_target";
    } else {
        fb = NULL;
    }
    if (!srm_h || !fb) {
        probe_log_item("ppa_srm_copy565_to_fb", &timing, false, 1);
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=ppa_srm_copy565_to_fb skipped srm=%d fb=%d "
                 "engine_null=%d fw=%d fh=%d stride=%lu",
                 srm_h ? 1 : 0, fb ? 1 : 0, engine_null, fw, fh,
                 (unsigned long)stride);
        *all_ok = false;
        return;
    }
    const uint32_t fb_bytes = (uint32_t)(fstride * PROBE_H * sizeof(uint16_t));
    ppa_srm_oper_config_t cfg;
    probe_ppa_srm_cfg(&cfg, plate, PROBE_W, PROBE_H, fb, PROBE_W, PROBE_H,
                      fb_bytes, 1.0f, 1.0f);
    bool ok = true;
    esp_err_t last_err = ESP_OK;
    for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
        const uint64_t t0 = probe_now_us();
        last_err = ppa_do_scale_rotate_mirror(srm_h, &cfg);
        probe_timing_add(&timing, t0, probe_now_us());
        if (last_err != ESP_OK) {
            ok = false;
            break;
        }
    }
    size_t mismatches = 0;
    unsigned max_err = 0;
    const bool checked = ok;
    if (ok) {
        probe_cache_invalidate(fb, fb_bytes);
        const uint16_t *srcp = (const uint16_t *)plate;
        const size_t fb_stride = (size_t)fstride;
        for (int y = 0; y < PROBE_H; ++y) {
            const uint16_t *srow = srcp + (size_t)y * PROBE_W;
            const uint16_t *drow = fb + (size_t)y * fb_stride;
            for (int x = 0; x < PROBE_W; ++x) {
                if (drow[x] != srow[x]) {
                    mismatches++;
                    const unsigned d = probe_diff565(drow[x], srow[x], NULL);
                    if (d > max_err) max_err = d;
                }
            }
        }
        if (mismatches) ok = false;
    } else {
        max_err = 1u;
    }
    if (!ok) *all_ok = false;
    probe_log_item("ppa_srm_copy565_to_fb", &timing, ok, max_err);
    const size_t line = esp_cache_get_line_size_by_addr(fb);
    const size_t align = line ? line : 4u;
    const bool cache_align_ok =
        ((uintptr_t)fb & (align - 1u)) == 0u &&
        ((size_t)fb_bytes & (align - 1u)) == 0u;
    size_t fb_align = 1u;
    while (fb_align < 4096u && (((uintptr_t)fb & fb_align) == 0u)) fb_align <<= 1;
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=ppa_srm_copy565_to_fb src=%s engine_null=%d "
             "fb=%p fb_align=%lu align64=%d align128=%d line=%lu cache_align_ok=%d "
             "fb_bytes=%lu err=%d(%s) checked=%d mismatches=%lu max_err=%u",
             src, engine_null, (void *)fb, (unsigned long)fb_align,
             ((uintptr_t)fb & 63u) == 0u, ((uintptr_t)fb & 127u) == 0u,
             (unsigned long)line, cache_align_ok ? 1 : 0, (unsigned long)fb_bytes,
             (int)last_err, esp_err_to_name(last_err), checked ? 1 : 0,
             (unsigned long)mismatches, max_err);
    /* Leave the idle screen clean (OFF is pure black). */
    raylib_lite_rgb565_fill(fb, 0, PROBE_PIXELS);
}

static void probe_ppa_copy_to_fb_partial(ppa_client_handle_t srm_h, render_ctx_t *ctx,
                                         uint8_t *plate, uint8_t *scratch, int height,
                                         bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    static const uint32_t rems[3] = {4u, 20u, 44u};
    const size_t rows_pixels = (size_t)PROBE_W * (size_t)height;
    const int block_h = height - 1;
    if (!srm_h || !plate || !scratch || height < 2) {
        render_fast_ppa_partial_set(ctx, false, 0u);
        probe_log_item("ppa_srm_copy565_to_fb_partial", &timing, false, 1);
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=ppa_srm_copy565_to_fb_partial skipped "
                 "srm=%d plate=%d scratch=%d",
                 srm_h ? 1 : 0, plate ? 1 : 0, scratch ? 1 : 0);
        *all_ok = false;
        return;
    }
    bool ok = true;
    uint32_t rem_mask = 0;
    size_t total_mismatches = 0;
    unsigned max_err = 0;
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=ppa_srm_copy565_to_fb_partial begin "
             "aligns=3 rems=4,20,44 scratch_align64=%d mode=cache_sync_delta_plate",
             ((uintptr_t)scratch & 63u) == 0u);
    for (unsigned ci = 0; ci < 3u; ++ci) {
        const uint32_t rem = rems[ci];
        const uint32_t head_bytes = PROBE_ALIGN - rem;
        const uint32_t head_px = head_bytes / 2u;
        const uint32_t block_w = PROBE_W - head_px;
        const uint32_t block_h_u = (uint32_t)block_h;
        uint16_t *fb = (uint16_t *)(scratch + rem);
        /* Dirty the target cache lines with unrelated data; the production
         * helper must invalidate them around the DMA and write back repairs. */
        probe_pattern565(fb, rows_pixels, 0xbad000u + ci);
        /* Dirty the source plate with sparse CPU writes emulating ambient
         * level-delta updates before the copy (requires C2M writeback). */
        probe_pattern565((uint16_t *)plate, rows_pixels, 0x5a5a00u + ci);
        uint16_t *pp = (uint16_t *)plate;
        for (uint32_t s = 0; s < 2048u; ++s) {
            const uint32_t idx =
                (uint32_t)(((uint64_t)s * 7919u + (uint64_t)ci * 977u) %
                           (uint64_t)rows_pixels);
            pp[idx] = (uint16_t)(pp[idx] ^ (uint16_t)(0x1234u + s));
        }
        bool case_ok =
            render_fast_ppa_partial_copy_probe_h(ctx, (void *)srm_h, fb,
                                                 (const uint16_t *)plate, height);
        size_t mismatches = 0;
        unsigned case_max_err = 0;
        if (case_ok) {
            const uint16_t *srcp = (const uint16_t *)plate;
            for (int y = 0; y < height; ++y) {
                const uint16_t *srow = srcp + (size_t)y * PROBE_W;
                const uint16_t *drow = fb + (size_t)y * PROBE_W;
                for (int x = 0; x < PROBE_W; ++x) {
                    if (drow[x] != srow[x]) {
                        mismatches++;
                        const unsigned d = probe_diff565(drow[x], srow[x], NULL);
                        if (d > case_max_err) case_max_err = d;
                    }
                }
            }
            if (mismatches) case_ok = false;
        } else {
            case_max_err = 255u;
        }
        if (case_ok) {
            for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
                const uint32_t idx =
                    (uint32_t)(((uint64_t)it * 3571u + (uint64_t)ci * 131u) %
                               (uint64_t)rows_pixels);
                pp[idx] = (uint16_t)(pp[idx] ^ (uint16_t)(1u + it));
                const uint64_t t0 = probe_now_us();
                const bool r = render_fast_ppa_partial_copy_probe_h(
                    ctx, (void *)srm_h, fb, (const uint16_t *)plate, height);
                probe_timing_add(&timing, t0, probe_now_us());
                if (!r) {
                    case_ok = false;
                    break;
                }
            }
        }
        if (!case_ok) ok = false;
        else rem_mask |= (1u << (rem >> 2));
        total_mismatches += mismatches;
        if (case_max_err > max_err) max_err = case_max_err;
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=ppa_srm_copy565_to_fb_partial case=%u "
                 "rem=%lu head_px=%lu head_bytes=%lu block_w=%lu block_h=%lu "
                 "height=%d mismatches=%lu max_err=%u ok=%d",
                 ci, (unsigned long)rem, (unsigned long)head_px,
                 (unsigned long)head_bytes, (unsigned long)block_w,
                 (unsigned long)block_h_u, height, (unsigned long)mismatches, case_max_err,
                 case_ok ? 1 : 0);
    }
    render_fast_ppa_partial_set(ctx, ok, ok ? rem_mask : 0u);
    if (!ok) *all_ok = false;
    probe_log_item("ppa_srm_copy565_to_fb_partial", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=ppa_srm_copy565_to_fb_partial aligns=3 "
             "rem_mask=0x%lx mismatches=%lu max_err=%u live_enabled=%d "
             "mode=cache_sync_delta_plate_cpu_head_tail",
             (unsigned long)rem_mask, (unsigned long)total_mismatches, max_err,
             ok ? 1 : 0);
}

static void probe_ppa(bool *all_ok, render_ctx_t *ctx)
{
    probe_timing_t timing;
    ESP_LOGI(PROBE_TAG,
             "flower_probe ppa_driver driver=esp_driver_ppa soc_ppa=%d psram_align=%u "
             "frame_bytes=%lu",
             (int)SOC_PPA_SUPPORTED, (unsigned)PROBE_ALIGN,
             (unsigned long)PROBE_FRAME_BYTES);

    ppa_client_config_t client_cfg;
    memset(&client_cfg, 0, sizeof(client_cfg));
    client_cfg.max_pending_trans_num = 1;
    client_cfg.data_burst_length = PPA_DATA_BURST_LENGTH_128;

    ppa_client_handle_t fill_h = NULL;
    ppa_client_handle_t srm_h = NULL;
    ppa_client_handle_t blend_h = NULL;
    client_cfg.oper_type = PPA_OPERATION_FILL;
    esp_err_t fill_reg = ppa_register_client(&client_cfg, &fill_h);
    client_cfg.oper_type = PPA_OPERATION_SRM;
    esp_err_t srm_reg = ppa_register_client(&client_cfg, &srm_h);
    client_cfg.oper_type = PPA_OPERATION_BLEND;
    esp_err_t blend_reg = ppa_register_client(&client_cfg, &blend_h);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=ppa_clients fill=%d srm=%d blend=%d errs=%d,%d,%d",
             fill_reg == ESP_OK ? 1 : 0, srm_reg == ESP_OK ? 1 : 0,
             blend_reg == ESP_OK ? 1 : 0, (int)fill_reg, (int)srm_reg, (int)blend_reg);

    uint8_t *fill_buf = probe_alloc(PROBE_FRAME_BYTES);
    uint8_t *bg = fill_buf;
    uint8_t *fg = NULL;
    uint8_t *out = NULL;

    /* ---- PPA fill: color + black ---- */
    if (fill_reg == ESP_OK && bg) {
        ppa_fill_oper_config_t cfg;
        probe_ppa_fill_cfg(&cfg, bg, 0xe4, 0x92, 0x39, 0xff);
        probe_timing_init(&timing);
        bool ok = true;
        esp_err_t last_err = ESP_OK;
        for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
            const uint64_t t0 = probe_now_us();
            last_err = ppa_do_fill(fill_h, &cfg);
            probe_timing_add(&timing, t0, probe_now_us());
            if (last_err != ESP_OK) {
                ok = false;
                break;
            }
        }
        unsigned max_err = 0;
        size_t mismatches = 0;
        const uint16_t expected = (uint16_t)(((0xe4u >> 3) << 11) |
                                             ((0x92u >> 2) << 5) | (0x39u >> 3));
        if (ok) {
            probe_cache_invalidate(bg, PROBE_FRAME_BYTES);
            const uint16_t *px = (const uint16_t *)bg;
            for (size_t i = 0; i < PROBE_PIXELS; ++i) {
                if (px[i] != expected) {
                    mismatches++;
                    const unsigned d = probe_diff565(px[i], expected, NULL);
                    if (d > max_err) max_err = d;
                }
            }
            if (mismatches) ok = false;
        } else {
            max_err = 1u;
        }
        if (!ok) *all_ok = false;
        probe_log_item("ppa_fill565", &timing, ok, max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=ppa_fill565 align64=%d err=%d mismatches=%lu "
                 "expected=0x%04x sample=0x%04x",
                 ((uintptr_t)bg & (PROBE_ALIGN - 1u)) == 0u, (int)last_err,
                 (unsigned long)mismatches, (unsigned)expected,
                 bg ? (unsigned)((const uint16_t *)bg)[0] : 0u);

        probe_ppa_fill_cfg(&cfg, bg, 0, 0, 0, 0xff);
        probe_pattern565((uint16_t *)bg, PROBE_PIXELS, 0xbeefu);
        probe_timing_init(&timing);
        ok = true;
        last_err = ESP_OK;
        for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
            const uint64_t t0 = probe_now_us();
            last_err = ppa_do_fill(fill_h, &cfg);
            probe_timing_add(&timing, t0, probe_now_us());
            if (last_err != ESP_OK) {
                ok = false;
                break;
            }
        }
        max_err = 0;
        mismatches = 0;
        if (ok) {
            probe_cache_invalidate(bg, PROBE_FRAME_BYTES);
            const uint16_t *px = (const uint16_t *)bg;
            for (size_t i = 0; i < PROBE_PIXELS; ++i) {
                if (px[i] != 0u) {
                    mismatches++;
                    const unsigned d = probe_diff565(px[i], 0u, NULL);
                    if (d > max_err) max_err = d;
                }
            }
            if (mismatches) ok = false;
        } else {
            max_err = 1u;
        }
        if (!ok) *all_ok = false;
        probe_log_item("ppa_fill565_black", &timing, ok, max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=ppa_fill565_black color=0x0000 err=%d "
                 "mismatches=%lu sample=0x%04x",
                 (int)last_err, (unsigned long)mismatches,
                 bg ? (unsigned)((const uint16_t *)bg)[0] : 0u);
    } else {
        probe_fail_item("ppa_fill565");
        probe_fail_item("ppa_fill565_black");
        *all_ok = false;
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=ppa_fill565 skipped fill_reg=%d alloc=%d",
                 (int)fill_reg, bg ? 1 : 0);
    }

    if (fill_buf) {
        heap_caps_free(fill_buf);
        fill_buf = NULL;
        bg = NULL;
    }

    /* ---- PPA SRM: identity copy ---- */
    uint8_t *srm_arena = probe_alloc(PROBE_FRAME_BYTES);
    if (srm_reg == ESP_OK && srm_h && srm_arena) {
        const int copy_h = PROBE_BLEND_H;
        const size_t copy_px = (size_t)PROBE_W * (size_t)copy_h;
        const size_t copy_bytes = copy_px * sizeof(uint16_t);
        const uint16_t *srm_src = (const uint16_t *)srm_arena;
        uint16_t *srm_dst = (uint16_t *)(srm_arena + copy_bytes);
        probe_pattern565((uint16_t *)srm_src, copy_px, 0x9abcu);
        memset(srm_dst, 0, copy_bytes);
        ppa_srm_oper_config_t cfg;
        probe_ppa_srm_cfg(&cfg, srm_src, PROBE_W, (uint32_t)copy_h, srm_dst,
                          PROBE_W, (uint32_t)copy_h, (uint32_t)copy_bytes, 1.0f,
                          1.0f);
        probe_timing_init(&timing);
        bool ok = true;
        esp_err_t last_err = ESP_OK;
        for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
            const uint64_t t0 = probe_now_us();
            last_err = ppa_do_scale_rotate_mirror(srm_h, &cfg);
            probe_timing_add(&timing, t0, probe_now_us());
            if (last_err != ESP_OK) {
                ok = false;
                break;
            }
        }
        unsigned max_err = 0;
        size_t mismatches = 0;
        if (ok) {
            probe_cache_invalidate(srm_dst, copy_bytes);
            for (size_t i = 0; i < copy_px; ++i) {
                if (srm_src[i] != srm_dst[i]) {
                    mismatches++;
                    const unsigned d = probe_diff565(srm_src[i], srm_dst[i], NULL);
                    if (d > max_err) max_err = d;
                }
            }
            if (mismatches) ok = false;
        } else {
            max_err = 1u;
        }
        if (!ok) *all_ok = false;
        probe_log_item("ppa_srm_copy565", &timing, ok, max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=ppa_srm_copy565 align64=%d err=%d(%s) "
                 "rows=%d bytes=%lu mismatches=%lu",
                 ((uintptr_t)srm_src & (PROBE_ALIGN - 1u)) == 0u &&
                     ((uintptr_t)srm_dst & (PROBE_ALIGN - 1u)) == 0u,
                 (int)last_err, esp_err_to_name(last_err), copy_h,
                 (unsigned long)copy_bytes, (unsigned long)mismatches);
    } else {
        probe_fail_item("ppa_srm_copy565");
        *all_ok = false;
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=ppa_srm_copy565 skipped srm_reg=%d alloc=%d",
                 (int)srm_reg, srm_arena ? 1 : 0);
    }

    /* ---- PPA SRM: scale 2.0x (240x120 -> 480x240) ---- */
    if (srm_reg == ESP_OK && srm_h && srm_arena) {
        const int sw = 240, sh = 120;
        const int ow = PROBE_W, oh = PROBE_H / 2;
        const size_t in_px = (size_t)sw * (size_t)sh;
        const size_t in_bytes = in_px * sizeof(uint16_t);
        const size_t out_px = (size_t)ow * (size_t)oh;
        const size_t out_bytes = out_px * sizeof(uint16_t);
        uint16_t *scale_src = (uint16_t *)srm_arena;
        uint16_t *scale_dst = (uint16_t *)(srm_arena + in_bytes);
        probe_pattern565(scale_src, in_px, 0x5ca1eu);
        memset(scale_dst, 0, out_bytes);
        ppa_srm_oper_config_t cfg;
        probe_ppa_srm_cfg(&cfg, scale_src, (uint32_t)sw, (uint32_t)sh, scale_dst,
                          (uint32_t)ow, (uint32_t)oh, (uint32_t)out_bytes, 2.0f,
                          2.0f);
        probe_timing_init(&timing);
        bool call_ok = true;
        esp_err_t last_err = ESP_OK;
        for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
            const uint64_t t0 = probe_now_us();
            last_err = ppa_do_scale_rotate_mirror(srm_h, &cfg);
            probe_timing_add(&timing, t0, probe_now_us());
            if (last_err != ESP_OK) {
                call_ok = false;
                break;
            }
        }
        size_t mism_nearest = 0, mism_bilinear = 0;
        unsigned err_nearest = 0, err_bilinear = 0;
        uint16_t s_out = 0, s_near = 0, s_bilin = 0;
        unsigned checked = 0;
        if (call_ok) {
            probe_cache_invalidate(scale_dst, out_bytes);
            for (unsigned si = 0; si < PROBE_SAMPLE_COUNT; ++si) {
                const int x = s_probe_samples[si][0], y = s_probe_samples[si][1];
                if (x >= ow || y >= oh) continue;
                checked++;
                const int sx = x >> 1, sy = y >> 1;
                const uint16_t near_px = scale_src[(size_t)sy * sw + (size_t)sx];
                const float fx = (float)x * 0.5f;
                const float fy = (float)y * 0.5f;
                int ix = (int)floorf(fx);
                int iy = (int)floorf(fy);
                float wx = fx - (float)ix, wy = fy - (float)iy;
                if (ix < 0) { ix = 0; wx = 0.0f; }
                if (iy < 0) { iy = 0; wy = 0.0f; }
                if (ix > sw - 2) { ix = sw - 2; wx = 0.0f; }
                if (iy > sh - 2) { iy = sh - 2; wy = 0.0f; }
                const uint16_t p00 = scale_src[(size_t)iy * sw + (size_t)ix];
                const uint16_t p10 = scale_src[(size_t)iy * sw + (size_t)ix + 1u];
                const uint16_t p01 = scale_src[(size_t)(iy + 1) * sw + (size_t)ix];
                const uint16_t p11 = scale_src[(size_t)(iy + 1) * sw + (size_t)ix + 1u];
                unsigned r00, g00, b00, r10, g10, b10, r01, g01, b01, r11, g11, b11;
                probe_unpack565(p00, &r00, &g00, &b00);
                probe_unpack565(p10, &r10, &g10, &b10);
                probe_unpack565(p01, &r01, &g01, &b01);
                probe_unpack565(p11, &r11, &g11, &b11);
                const float top_r = (1.0f - wx) * (float)r00 + wx * (float)r10;
                const float top_g = (1.0f - wx) * (float)g00 + wx * (float)g10;
                const float top_b = (1.0f - wx) * (float)b00 + wx * (float)b10;
                const float bot_r = (1.0f - wx) * (float)r01 + wx * (float)r11;
                const float bot_g = (1.0f - wx) * (float)g01 + wx * (float)g11;
                const float bot_b = (1.0f - wx) * (float)b01 + wx * (float)b11;
                const uint16_t bilin_px = probe_pack565(
                    (unsigned)((1.0f - wy) * top_r + wy * bot_r + 0.5f),
                    (unsigned)((1.0f - wy) * top_g + wy * bot_g + 0.5f),
                    (unsigned)((1.0f - wy) * top_b + wy * bot_b + 0.5f));
                const uint16_t got = scale_dst[(size_t)y * ow + (size_t)x];
                if (got != near_px) {
                    mism_nearest++;
                    const unsigned d = probe_diff565(got, near_px, NULL);
                    if (d > err_nearest) err_nearest = d;
                }
                if (got != bilin_px) {
                    mism_bilinear++;
                    const unsigned d = probe_diff565(got, bilin_px, NULL);
                    if (d > err_bilinear) err_bilinear = d;
                }
                if (checked == 1u) {
                    s_out = got;
                    s_near = near_px;
                    s_bilin = bilin_px;
                }
            }
        }
        const bool ok = call_ok;
        if (!ok) *all_ok = false;
        const unsigned scale_max_err =
            call_ok ? (err_nearest > err_bilinear ? err_nearest : err_bilinear) : 1u;
        probe_log_item("ppa_srm_scale565", &timing, ok, scale_max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=ppa_srm_scale565 in=240x120 out=480x240 "
                 "scale=2.0 filter_api=none err=%d mism_nearest=%lu max_err_nearest=%u "
                 "mism_bilinear=%lu max_err_bilinear=%u samples=%u sample_out=0x%04x "
                 "sample_near=0x%04x sample_bilin=0x%04x",
                 (int)last_err, (unsigned long)mism_nearest, err_nearest,
                 (unsigned long)mism_bilinear, err_bilinear, checked,
                 (unsigned)s_out, (unsigned)s_near, (unsigned)s_bilin);
    } else {
        probe_fail_item("ppa_srm_scale565");
        *all_ok = false;
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=ppa_srm_scale565 skipped");
    }

    /* ---- PPA SRM: copy to real framebuffer pointer ---- */
    if (srm_reg == ESP_OK && srm_h && srm_arena) {
        probe_pattern565((uint16_t *)srm_arena, PROBE_PIXELS, 0xc0deu);
        probe_ppa_copy_to_fb_item(srm_h, ctx, srm_arena, all_ok);
        heap_caps_free(srm_arena);
        srm_arena = NULL;
        uint8_t *part = probe_alloc(2u * PROBE_BLEND_BYTES + 2u * PROBE_ALIGN);
        if (part) {
            const size_t plate_bytes = PROBE_BLEND_BYTES;
            probe_ppa_copy_to_fb_partial(srm_h, ctx, part, part + plate_bytes,
                                         PROBE_BLEND_H, all_ok);
            heap_caps_free(part);
        } else {
            probe_fail_item("ppa_srm_copy565_to_fb_partial");
            *all_ok = false;
            ESP_LOGE(PROBE_TAG,
                     "flower_probe detail item=ppa_srm_copy565_to_fb_partial "
                     "alloc_failed");
        }
    } else {
        probe_fail_item("ppa_srm_copy565_to_fb");
        probe_fail_item("ppa_srm_copy565_to_fb_partial");
        *all_ok = false;
        if (srm_arena) heap_caps_free(srm_arena);
    }
    srm_arena = NULL;

    /* ---- PPA blend: RGB565 fg + fixed alpha sweep (0/128/255) ---- */
    bool inplace_ok = false;
    uint8_t *blend_arena = probe_alloc(PROBE_FRAME_BYTES);
    bg = blend_arena;
    fg = blend_arena ? blend_arena + PROBE_BLEND_BYTES : NULL;
    out = blend_arena ? blend_arena + 2u * PROBE_BLEND_BYTES : NULL;
    if (blend_reg == ESP_OK && blend_h && bg && fg && out) {
        static const unsigned alphas[3] = {0u, 128u, 255u};
        static const char *const names[3] = {"ppa_blend565_a0", "ppa_blend565",
                                             "ppa_blend565_a255"};
        for (unsigned ai = 0; ai < 3u; ++ai) {
            const unsigned alpha = alphas[ai];
            probe_pattern565((uint16_t *)bg, PROBE_BLEND_PIXELS, 0x1111u + ai * 0x111u);
            probe_pattern565((uint16_t *)fg, PROBE_BLEND_PIXELS, 0x2222u + ai * 0x222u);
            memset(out, 0, PROBE_BLEND_BYTES);
            ppa_blend_oper_config_t cfg;
            probe_ppa_blend_cfg(&cfg, bg, fg, out, PPA_BLEND_COLOR_MODE_RGB565,
                                PPA_BLEND_COLOR_MODE_RGB565, PPA_BLEND_COLOR_MODE_RGB565);
            probe_ppa_blend_rows_cfg(&cfg, PROBE_BLEND_H);
            cfg.fg_alpha_update_mode = PPA_ALPHA_FIX_VALUE;
            cfg.fg_alpha_fix_val = alpha;
            probe_timing_init(&timing);
            bool call_ok = true;
            esp_err_t last_err = ESP_OK;
            for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
                const uint64_t t0 = probe_now_us();
                last_err = ppa_do_blend(blend_h, &cfg);
                probe_timing_add(&timing, t0, probe_now_us());
                if (last_err != ESP_OK) {
                    call_ok = false;
                    break;
                }
            }
            probe_rgb565_cmp_t cmp;
            memset(&cmp, 0, sizeof(cmp));
            bool ok = call_ok;
            if (call_ok) {
                probe_cache_invalidate(out, PROBE_BLEND_BYTES);
                probe_eval_rgb565_blend_n((const uint16_t *)bg, (const uint16_t *)fg,
                                          (const uint16_t *)out, PROBE_BLEND_PIXELS,
                                          alpha, false, 0u, &cmp);
                if (alpha == 0u && cmp.changed != 0u) ok = false;
                if (alpha == 255u) {
                    size_t fg_mism = 0;
                    const uint16_t *fp = (const uint16_t *)fg;
                    const uint16_t *op = (const uint16_t *)out;
                    for (size_t i = 0; i < PROBE_BLEND_PIXELS; ++i) {
                        if (op[i] != fp[i]) fg_mism++;
                    }
                    if (fg_mism) ok = false;
                }
                if (alpha == 128u && cmp.changed == 0u) ok = false;
            }
            if (!ok) *all_ok = false;
            probe_log_item(names[ai], &timing, ok,
                           call_ok ? (unsigned)(cmp.max_err_engine > cmp.max_err_lerp
                                                    ? cmp.max_err_engine
                                                    : cmp.max_err_lerp)
                                   : 1u);
            ESP_LOGI(PROBE_TAG,
                     "flower_probe detail item=%s fg_cm=RGB565 bg_cm=RGB565 out_cm=RGB565 "
                     "rows=%d alpha=%u err=%d(%s) mism_engine=%lu max_err_engine=%u "
                     "mism_lerp=%lu max_err_lerp=%u changed=%lu",
                     names[ai], PROBE_BLEND_H, alpha, (int)last_err,
                     esp_err_to_name(last_err),
                     (unsigned long)cmp.mism_engine, cmp.max_err_engine,
                     (unsigned long)cmp.mism_lerp, cmp.max_err_lerp,
                     (unsigned long)cmp.changed);
            if (call_ok) probe_log_rgb565_samples(names[ai], &cmp, alpha);
        }

        /* In-place RGB565 blend (out == bg), fixed alpha 128. */
        const uint32_t bg_seed = 0x3333u;
        probe_pattern565((uint16_t *)fg, PROBE_BLEND_PIXELS, 0x4444u);
        ppa_blend_oper_config_t cfg;
        probe_ppa_blend_cfg(&cfg, bg, fg, bg, PPA_BLEND_COLOR_MODE_RGB565,
                            PPA_BLEND_COLOR_MODE_RGB565, PPA_BLEND_COLOR_MODE_RGB565);
        probe_ppa_blend_rows_cfg(&cfg, PROBE_BLEND_H);
        cfg.fg_alpha_update_mode = PPA_ALPHA_FIX_VALUE;
        cfg.fg_alpha_fix_val = 128u;
        probe_timing_init(&timing);
        bool call_ok = true;
        esp_err_t last_err = ESP_OK;
        for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
            probe_pattern565((uint16_t *)bg, PROBE_BLEND_PIXELS, bg_seed);
            const uint64_t t0 = probe_now_us();
            last_err = ppa_do_blend(blend_h, &cfg);
            probe_timing_add(&timing, t0, probe_now_us());
            if (last_err != ESP_OK) {
                call_ok = false;
                break;
            }
        }
        probe_rgb565_cmp_t cmp;
        memset(&cmp, 0, sizeof(cmp));
        bool ok = call_ok;
        if (call_ok) {
            probe_cache_invalidate(bg, PROBE_BLEND_BYTES);
            probe_eval_rgb565_blend_n((const uint16_t *)bg, (const uint16_t *)fg,
                                      (const uint16_t *)bg, PROBE_BLEND_PIXELS,
                                      128u, true, bg_seed, &cmp);
            if (cmp.changed == 0u) ok = false;
        }
        inplace_ok = (last_err == ESP_OK);
        if (!ok) *all_ok = false;
        probe_log_item("ppa_blend565_inplace", &timing, ok,
                       call_ok ? (unsigned)(cmp.max_err_engine > cmp.max_err_lerp
                                                ? cmp.max_err_engine
                                                : cmp.max_err_lerp)
                               : 1u);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=ppa_blend565_inplace out_eq_bg=1 rows=%d alpha=128 "
                 "err=%d(%s) mism_engine=%lu max_err_engine=%u mism_lerp=%lu "
                 "max_err_lerp=%u changed=%lu",
                 PROBE_BLEND_H, (int)last_err, esp_err_to_name(last_err),
                 (unsigned long)cmp.mism_engine, cmp.max_err_engine,
                 (unsigned long)cmp.mism_lerp, cmp.max_err_lerp,
                 (unsigned long)cmp.changed);
        if (call_ok) probe_log_rgb565_samples("ppa_blend565_inplace", &cmp, 128u);

        /* A8 fg with fixed RGB888 color. */
        const unsigned fix_r = 0xe0u, fix_g = 0x80u, fix_b = 0x20u;
        probe_pattern565((uint16_t *)bg, PROBE_BLEND_PIXELS, 0x5555u);
        probe_pattern8(fg, PROBE_BLEND_PIXELS, 0x11u);
        memset(out, 0, PROBE_BLEND_BYTES);
        probe_ppa_blend_cfg(&cfg, bg, fg, out, PPA_BLEND_COLOR_MODE_RGB565,
                            PPA_BLEND_COLOR_MODE_A8, PPA_BLEND_COLOR_MODE_RGB565);
        probe_ppa_blend_rows_cfg(&cfg, PROBE_BLEND_H);
        cfg.in_fg.blend_cm = PPA_BLEND_COLOR_MODE_A8;
        cfg.fg_fix_rgb_val.r = (uint8_t)fix_r;
        cfg.fg_fix_rgb_val.g = (uint8_t)fix_g;
        cfg.fg_fix_rgb_val.b = (uint8_t)fix_b;
        cfg.fg_alpha_update_mode = PPA_ALPHA_NO_CHANGE;
        probe_timing_init(&timing);
        call_ok = true;
        last_err = ESP_OK;
        for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
            const uint64_t t0 = probe_now_us();
            last_err = ppa_do_blend(blend_h, &cfg);
            probe_timing_add(&timing, t0, probe_now_us());
            if (last_err != ESP_OK) {
                call_ok = false;
                break;
            }
        }
        size_t mism_lerp = 0, mism_eng = 0;
        unsigned err_lerp = 0, err_eng = 0;
        uint16_t s_bg = 0, s_a = 0, s_out = 0, s_exp_lerp = 0, s_exp_eng = 0;
        if (call_ok) {
            probe_cache_invalidate(out, PROBE_BLEND_BYTES);
            const uint16_t *bp = (const uint16_t *)bg;
            const uint8_t *ap = fg;
            const uint16_t *op = (const uint16_t *)out;
            for (size_t i = 0; i < PROBE_BLEND_PIXELS; ++i) {
                const uint16_t exp_l =
                    probe_lerp_fix565(bp[i], fix_r, fix_g, fix_b, ap[i]);
                const uint32_t packed = fix_r | (fix_g << 8) | (fix_b << 16) |
                                        ((uint32_t)ap[i] << 24);
                const uint16_t exp_e =
                    probe_overlay_blend_white(bp[i], packed, 255u);
                if (op[i] != exp_l) {
                    mism_lerp++;
                    const unsigned d = probe_diff565(op[i], exp_l, NULL);
                    if (d > err_lerp) err_lerp = d;
                }
                if (op[i] != exp_e) {
                    mism_eng++;
                    const unsigned d = probe_diff565(op[i], exp_e, NULL);
                    if (d > err_eng) err_eng = d;
                }
                if (i == 0u) {
                    s_bg = bp[i];
                    s_a = ap[i];
                    s_out = op[i];
                    s_exp_lerp = exp_l;
                    s_exp_eng = exp_e;
                }
            }
        }
        ok = call_ok;
        if (!ok) *all_ok = false;
        const unsigned a8_max_err =
            call_ok ? (err_lerp > err_eng ? err_lerp : err_eng) : 1u;
        probe_log_item("ppa_blend_a8_fix", &timing, ok, a8_max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=ppa_blend_a8_fix fg_cm=A8 fix_rgb=%02x%02x%02x "
                 "rows=%d alpha_mode=NO_CHANGE err=%d mism_lerp=%lu max_err_lerp=%u "
                 "mism_engine=%lu max_err_engine=%u sample_bg=0x%04x sample_a=%u "
                 "sample_out=0x%04x sample_exp_lerp=0x%04x sample_exp_engine=0x%04x",
                 fix_r, fix_g, fix_b, PROBE_BLEND_H, (int)last_err,
                 (unsigned long)mism_lerp, err_lerp, (unsigned long)mism_eng, err_eng,
                 (unsigned)s_bg,
                 (unsigned)s_a, (unsigned)s_out, (unsigned)s_exp_lerp,
                 (unsigned)s_exp_eng);

        /* Non-blocking blend enqueue/wait latency. */
        probe_pattern565((uint16_t *)bg, PROBE_BLEND_PIXELS, 0x6666u);
        probe_pattern565((uint16_t *)fg, PROBE_BLEND_PIXELS, 0x7777u);
        memset(out, 0, PROBE_BLEND_BYTES);
        probe_ppa_blend_cfg(&cfg, bg, fg, out, PPA_BLEND_COLOR_MODE_RGB565,
                            PPA_BLEND_COLOR_MODE_RGB565, PPA_BLEND_COLOR_MODE_RGB565);
        probe_ppa_blend_rows_cfg(&cfg, PROBE_BLEND_H);
        cfg.fg_alpha_update_mode = PPA_ALPHA_FIX_VALUE;
        cfg.fg_alpha_fix_val = 128u;
        const ppa_event_callbacks_t cbs = {.on_trans_done = probe_ppa_done_cb};
        esp_err_t cb_err = ppa_client_register_event_callbacks(blend_h, &cbs);
        probe_timing_t done_timing;
        probe_timing_init(&done_timing);
        uint64_t enq_sum = 0, enq_max = 0, spin_sum = 0;
        uint32_t cb_count = 0;
        ok = cb_err == ESP_OK;
        last_err = cb_err;
        if (ok) {
            cfg.mode = PPA_TRANS_MODE_NON_BLOCKING;
            cfg.user_data = (void *)0x1;
            for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
                s_ppa_done = 0u;
                const uint64_t t0 = probe_now_us();
                last_err = ppa_do_blend(blend_h, &cfg);
                const uint64_t t_enq = probe_now_us();
                if (last_err != ESP_OK) {
                    ok = false;
                    break;
                }
                const uint64_t enq = t_enq >= t0 ? t_enq - t0 : 0u;
                enq_sum += enq;
                if (enq > enq_max) enq_max = enq;
                uint32_t spins = 0;
                uint64_t t_done = t_enq;
                for (;;) {
                    if (s_ppa_done) {
                        cb_count++;
                        t_done = probe_now_us();
                        break;
                    }
                    spins++;
                    if ((spins & 0xfffu) == 0u) {
                        t_done = probe_now_us();
                        if (t_done - t0 >= PROBE_PPA_TIMEOUT_US) break;
                    }
                }
                spin_sum += spins;
                probe_timing_add(&done_timing, t0, t_done);
                if (!s_ppa_done) {
                    ok = false;
                    last_err = ESP_ERR_TIMEOUT;
                    break;
                }
            }
        }
        probe_rgb565_cmp_t nb_cmp;
        memset(&nb_cmp, 0, sizeof(nb_cmp));
        if (ok) {
            probe_cache_invalidate(out, PROBE_BLEND_BYTES);
            probe_eval_rgb565_blend_n((const uint16_t *)bg, (const uint16_t *)fg,
                                      (const uint16_t *)out, PROBE_BLEND_PIXELS,
                                      128u, false, 0u, &nb_cmp);
        }
        if (!ok) *all_ok = false;
        probe_log_item("ppa_blend_nonblocking", &done_timing, ok,
                       ok ? (nb_cmp.max_err_engine > nb_cmp.max_err_lerp
                                 ? nb_cmp.max_err_engine
                                 : nb_cmp.max_err_lerp)
                          : 1u);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=ppa_blend_nonblocking rows=%d cb=%d cb_count=%lu "
                 "enq_avg_us=%lu enq_max_us=%lu spin_avg=%lu err=%d(%s) "
                 "mism_engine=%lu max_err_engine=%u mism_lerp=%lu max_err_lerp=%u",
                 PROBE_BLEND_H, cb_err == ESP_OK ? 1 : 0, (unsigned long)cb_count,
                 (unsigned long)(PROBE_ITERS ? (enq_sum + PROBE_ITERS / 2u) / PROBE_ITERS
                                             : 0u),
                 (unsigned long)enq_max,
                 (unsigned long)(PROBE_ITERS ? spin_sum / PROBE_ITERS : 0u),
                 (int)last_err, esp_err_to_name(last_err),
                 (unsigned long)nb_cmp.mism_engine, nb_cmp.max_err_engine,
                 (unsigned long)nb_cmp.mism_lerp, nb_cmp.max_err_lerp);
    } else {
        static const char *const skipped[] = {
            "ppa_blend565_a0", "ppa_blend565", "ppa_blend565_a255",
            "ppa_blend565_inplace", "ppa_blend_a8_fix", "ppa_blend_nonblocking",
        };
        for (size_t i = 0; i < sizeof(skipped) / sizeof(skipped[0]); ++i) {
            probe_fail_item(skipped[i]);
        }
        *all_ok = false;
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=ppa_blend skipped blend_reg=%d alloc_bg=%d "
                 "alloc_fg=%d alloc_out=%d",
                 (int)blend_reg, bg ? 1 : 0, fg ? 1 : 0, out ? 1 : 0);
    }

    /* ---- PPA blend: ARGB8888 foreground over RGB565 bg/out ---- */
    if (blend_reg == ESP_OK && blend_h && bg && fg && out) {
        const int argb_h = PROBE_BLEND_H;
        uint8_t *argb = blend_arena + PROBE_BLEND_BYTES;
        uint8_t *out2 = blend_arena + 3u * PROBE_BLEND_BYTES;
        if (blend_h && bg && argb && out2) {
            uint8_t *bout = inplace_ok ? bg : out2;
            const uint32_t bg_seed = 0x8888u;

            /* subcase runner: straight or premul ARGB input, alpha modes. */
            for (unsigned sub = 0; sub < 3u; ++sub) {
                /* sub 0: straight NO_CHANGE; sub 1: premul NO_CHANGE;
                 * sub 2: straight SCALE 0.6. */
                const int mode = (sub == 2u) ? 2 : 0;
                const bool is_premul = (sub == 1u);
                const float ratio = 0.6f;
                probe_pattern565((uint16_t *)bg, PROBE_BLEND_PIXELS, bg_seed);
                /* Fill ARGB foreground. */
                for (int y = 0; y < argb_h; ++y) {
                    for (int x = 0; x < PROBE_W; ++x) {
                        const size_t i = (size_t)y * PROBE_W + (size_t)x;
                        const uint16_t c = probe_pattern565_at(i, 0x9999u);
                        unsigned r, g, b;
                        probe_unpack565(c, &r, &g, &b);
                        unsigned a = (unsigned)((x * 13 + y * 29 + 7) & 0xff);
                        const unsigned sel = (unsigned)((x + y) & 31);
                        if (sel == 0u) a = 0u;
                        else if (sel == 1u) a = 255u;
                        else if (sel == 2u) a = 128u;
                        if (is_premul) {
                            r = (r * a + 127u) / 255u;
                            g = (g * a + 127u) / 255u;
                            b = (b * a + 127u) / 255u;
                        }
                        const uint32_t v = (a << 24) | (r << 16) | (g << 8) | b;
                        memcpy(argb + i * 4u, &v, sizeof(v));
                    }
                }
                memset(bout, 0, PROBE_BLEND_BYTES);
                ppa_blend_oper_config_t cfg;
                probe_ppa_blend_cfg(&cfg, bg, argb, bout,
                                    PPA_BLEND_COLOR_MODE_RGB565,
                                    PPA_BLEND_COLOR_MODE_ARGB8888,
                                    PPA_BLEND_COLOR_MODE_RGB565);
                probe_ppa_blend_rows_cfg(&cfg, argb_h);
                cfg.bg_alpha_update_mode = PPA_ALPHA_NO_CHANGE;
                if (mode == 0) {
                    cfg.fg_alpha_update_mode = PPA_ALPHA_NO_CHANGE;
                } else {
                    cfg.fg_alpha_update_mode = PPA_ALPHA_SCALE;
                    cfg.fg_alpha_scale_ratio = ratio;
                }
                probe_timing_init(&timing);
                bool call_ok = true;
                esp_err_t last_err = ESP_OK;
                for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
                    /* in-place output shares bg with background input: refill. */
                    if (bout == bg) {
                        probe_pattern565((uint16_t *)bg, PROBE_BLEND_PIXELS, bg_seed);
                    }
                    const uint64_t t0 = probe_now_us();
                    last_err = ppa_do_blend(blend_h, &cfg);
                    probe_timing_add(&timing, t0, probe_now_us());
                    if (last_err != ESP_OK) {
                        call_ok = false;
                        break;
                    }
                }
                const size_t rows = (size_t)argb_h;
                size_t mism_straight = 0, mism_premul_model = 0;
                unsigned err_straight = 0, err_premul_model = 0;
                size_t samples_n = 0;
                uint32_t smp_idx[2] = {0, 0};
                uint32_t smp_fg[2] = {0, 0};
                uint16_t smp_bg[2] = {0, 0}, smp_out[2] = {0, 0};
                uint16_t smp_str[2] = {0, 0}, smp_prm[2] = {0, 0};
                if (call_ok) {
                    probe_cache_invalidate(bout, PROBE_BLEND_BYTES);
                    const uint16_t *bp = (const uint16_t *)bg;
                    const uint16_t *op = (const uint16_t *)bout;
                    const uint8_t *fp = argb;
                    for (size_t y = 0; y < rows; ++y) {
                        const uint16_t *brow = bp + y * PROBE_W;
                        const uint16_t *orow = op + y * PROBE_W;
                        const uint8_t *frow = fp + y * PROBE_W * 4u;
                        for (size_t x = 0; x < PROBE_W; ++x) {
                            const size_t i = y * PROBE_W + x;
                            const uint8_t b0 = frow[x * 4u + 0u];
                            const uint8_t g0 = frow[x * 4u + 1u];
                            const uint8_t r0 = frow[x * 4u + 2u];
                            const uint8_t a0 = frow[x * 4u + 3u];
                            const uint16_t bval = (bout == bg)
                                                      ? probe_pattern565_at(i, bg_seed)
                                                      : brow[x];
                            unsigned eff_a = a0;
                            if (mode == 2) {
                                const unsigned val = (unsigned)(ratio * 256.0f);
                                eff_a = (unsigned)(((unsigned)a0 * val) >> 8);
                            }
                            const uint32_t pk = (uint32_t)r0 | ((uint32_t)g0 << 8) |
                                                ((uint32_t)b0 << 16) |
                                                ((uint32_t)eff_a << 24);
                            const uint16_t exp_str =
                                probe_overlay_blend_white(bval, pk, 255u);
                            /* Additive (premultiplied) model: fg + bg*(1-a). */
                            unsigned br, bgc, bb;
                            probe_unpack565(bval, &br, &bgc, &bb);
                            const unsigned inv = 255u - eff_a;
                            const uint16_t exp_prm = probe_pack565(
                                (unsigned)r0 + (br * inv + 127u) / 255u,
                                (unsigned)g0 + (bgc * inv + 127u) / 255u,
                                (unsigned)b0 + (bb * inv + 127u) / 255u);
                            const uint16_t got = orow[x];
                            if (got != exp_str) {
                                mism_straight++;
                                const unsigned d = probe_diff565(got, exp_str, NULL);
                                if (d > err_straight) err_straight = d;
                            }
                            if (got != exp_prm) {
                                mism_premul_model++;
                                const unsigned d = probe_diff565(got, exp_prm, NULL);
                                if (d > err_premul_model) err_premul_model = d;
                            }
                            if (samples_n < 2u && (i == 0u || got != exp_str)) {
                                bool dup = false;
                                for (unsigned k = 0; k < samples_n; ++k) {
                                    if (smp_idx[k] == (uint32_t)i) dup = true;
                                }
                                if (!dup) {
                                    smp_idx[samples_n] = (uint32_t)i;
                                    smp_fg[samples_n] = (uint32_t)r0 |
                                        ((uint32_t)g0 << 8) | ((uint32_t)b0 << 16) |
                                        ((uint32_t)a0 << 24);
                                    smp_bg[samples_n] = bval;
                                    smp_out[samples_n] = got;
                                    smp_str[samples_n] = exp_str;
                                    smp_prm[samples_n] = exp_prm;
                                    samples_n++;
                                }
                            }
                        }
                    }
                }
                const bool ok = call_ok;
                if (!ok) *all_ok = false;
                const unsigned argb_max_err =
                    call_ok ? (err_straight > err_premul_model ? err_straight
                                                               : err_premul_model)
                            : 1u;
                const char *item = (sub == 0u) ? "ppa_blend_argb8888_fg"
                                   : (sub == 1u) ? "ppa_blend_argb8888_premul"
                                                 : "ppa_blend_argb8888_scale06";
                probe_log_item(item, &timing, ok, argb_max_err);
                ESP_LOGI(PROBE_TAG,
                         "flower_probe detail item=%s fg_cm=ARGB8888 out_cm=RGB565 "
                         "alpha_mode=%s premul=%d argb_h=%d err=%d(%s) "
                         "mism_straight=%lu max_err_straight=%u mism_premul=%lu "
                         "max_err_premul=%u",
                         item, mode == 2 ? "SCALE_060" : "NO_CHANGE",
                         is_premul ? 1 : 0, argb_h, (int)last_err,
                         esp_err_to_name(last_err), (unsigned long)mism_straight,
                         err_straight, (unsigned long)mism_premul_model,
                         err_premul_model);
                for (size_t si = 0; si < samples_n; ++si) {
                    ESP_LOGI(PROBE_TAG,
                             "flower_probe detail item=%s sample=%u idx=%lu "
                             "fg_argb=0x%08lx bg=0x%04x out=0x%04x exp_straight=0x%04x "
                             "exp_premul=0x%04x",
                             item, (unsigned)si, (unsigned long)smp_idx[si],
                             (unsigned long)smp_fg[si], (unsigned)smp_bg[si],
                             (unsigned)smp_out[si], (unsigned)smp_str[si],
                             (unsigned)smp_prm[si]);
                }
            }

            /* PPA_ALPHA_SCALE ratio availability: 1.0 and 0.0 rejected. */
            const float bad_ratios[2] = {1.0f, 0.0f};
            for (unsigned ri = 0; ri < 2u; ++ri) {
                ppa_blend_oper_config_t cfg;
                probe_ppa_blend_cfg(&cfg, bg, argb, inplace_ok ? bg : out2,
                                    PPA_BLEND_COLOR_MODE_RGB565,
                                    PPA_BLEND_COLOR_MODE_ARGB8888,
                                    PPA_BLEND_COLOR_MODE_RGB565);
                probe_ppa_blend_rows_cfg(&cfg, argb_h);
                cfg.fg_alpha_update_mode = PPA_ALPHA_SCALE;
                cfg.fg_alpha_scale_ratio = bad_ratios[ri];
                const esp_err_t err = ppa_do_blend(blend_h, &cfg);
                ESP_LOGI(PROBE_TAG,
                         "flower_probe detail item=ppa_blend_argb8888_scale "
                         "ratio_x10=%d err=%d(%s) supported=%d",
                         ri == 0u ? 10 : 0, (int)err, esp_err_to_name(err),
                         err == ESP_OK ? 1 : 0);
            }
        } else {
            probe_fail_item("ppa_blend_argb8888_fg");
            probe_fail_item("ppa_blend_argb8888_premul");
            probe_fail_item("ppa_blend_argb8888_scale06");
            *all_ok = false;
            ESP_LOGE(PROBE_TAG,
                     "flower_probe detail item=ppa_blend_argb8888 skipped alloc="
                     "argb=%d out2=%d inplace=%d",
                     argb ? 1 : 0, out2 ? 1 : 0, inplace_ok ? 1 : 0);
        }
        (void)argb;
        (void)out2;
    } else {
        probe_fail_item("ppa_blend_argb8888_fg");
        probe_fail_item("ppa_blend_argb8888_premul");
        probe_fail_item("ppa_blend_argb8888_scale06");
        *all_ok = false;
    }

    if (blend_h && blend_reg == ESP_OK) { (void)ppa_unregister_client(blend_h); }
    if (srm_h && srm_reg == ESP_OK) { (void)ppa_unregister_client(srm_h); }
    if (fill_h && fill_reg == ESP_OK) { (void)ppa_unregister_client(fill_h); }
    if (blend_arena) heap_caps_free(blend_arena);
    (void)fg;
    (void)out;
}

/* ---------------- 4: rotated hero blit ---------------- */

static int probe_py_round(double v)
{
    const double f = floor(v);
    const double diff = v - f;
    if (diff > 0.5) return (int)(f + 1.0);
    if (diff < 0.5) return (int)f;
    const int fi = (int)f;
    return (fi & 1) ? fi + 1 : fi;
}

static void probe_pil_bounds(int w, int h, double rot, int *nw, int *nh)
{
    const double rad = 3.14159265358979323846 / 180.0;
    const double ang = -rot * rad;
    const double c = round(cos(ang) * 1e15) / 1e15;
    const double s = round(sin(ang) * 1e15) / 1e15;
    const double cx = w * 0.5, cy = h * 0.5;
    static const double px[4] = {0.0, 1.0, 1.0, 0.0};
    static const double py[4] = {0.0, 0.0, 1.0, 1.0};
    double minx = 1e30, maxx = -1e30, miny = 1e30, maxy = -1e30;
    for (int i = 0; i < 4; ++i) {
        const double dx = px[i] * w - cx;
        const double dy = py[i] * h - cy;
        const double tx = c * dx + s * dy + cx;
        const double ty = -s * dx + c * dy + cy;
        if (tx < minx) minx = tx;
        if (tx > maxx) maxx = tx;
        if (ty < miny) miny = ty;
        if (ty > maxy) maxy = ty;
    }
    *nw = (int)ceil(maxx) - (int)floor(minx);
    *nh = (int)ceil(maxy) - (int)floor(miny);
}

static void probe_hero_blit(render_ctx_t *ctx, uint16_t *target, bool *all_ok)
{
    if (!ctx || !target) {
        *all_ok = false;
        return;
    }
    const bool saved_coverage = ctx->coverage_mode;
    const int saved_cam_x = ctx->cam_x, saved_cam_y = ctx->cam_y;
    ctx->coverage_mode = false;
    ctx->cam_x = 0;
    ctx->cam_y = 0;
    if (!render_fast_probe_begin(ctx, target, PROBE_W, PROBE_H, PROBE_W)) {
        *all_ok = false;
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=hero_blit probe_begin_failed");
        ctx->coverage_mode = saved_coverage;
        ctx->cam_x = saved_cam_x;
        ctx->cam_y = saved_cam_y;
        return;
    }

    const float rot_design = 3.0f;
    const int w = 552, h = 552;
    int nw = w, nh = h;
    probe_pil_bounds(w, h, (double)rot_design, &nw, &nh);
    const double cxd = 240.0, cyd = 240.0;
    const double dx = probe_py_round(cxd - (double)nw * 0.5);
    const double dy = probe_py_round(cyd - (double)nh * 0.5);
    Rectangle dest;
    dest.x = (float)(dx + (double)nw * 0.5);
    dest.y = (float)(dy + (double)nh * 0.5);
    dest.width = (float)w;
    dest.height = (float)h;
    const Vector2 origin = {(float)w * 0.5f, (float)h * 0.5f};
    const Rectangle src = ctx->hero_src[APP_RENDER_HERO_552];
    const Texture2D tex = ctx->hero.atlas.texture;

    const struct {
        const char *item;
        uint8_t alpha;
        uint16_t bg;
    } cases[2] = {
        {"hero_blit_rot3_a255", 255u, 0x18e3u},
        {"hero_blit_rot3_a128", 128u, 0x0000u},
    };
    for (unsigned ci = 0; ci < 2u; ++ci) {
        const uint8_t tint_a = cases[ci].alpha;
        const uint16_t bg = cases[ci].bg;
        const Color tint = {255, 255, 255, tint_a};
        render_fast_stats_t before;
        render_fast_get_stats(ctx, &before);
        probe_timing_t timing;
        probe_timing_init(&timing);
        for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
            raylib_lite_rgb565_fill(target, bg, PROBE_PIXELS);
            const uint64_t t0 = probe_now_us();
            r_blit_center(ctx, tex, src, 240.0f, 240.0f, w, h, false, rot_design, tint);
            probe_timing_add(&timing, t0, probe_now_us());
        }
        render_fast_stats_t after;
        render_fast_get_stats(ctx, &after);
        unsigned max_err = 0;
        unsigned samples_ok = 0, samples_checked = 0;
        for (unsigned i = 0; i < PROBE_SAMPLE_COUNT; ++i) {
            const int sx = s_probe_samples[i][0], sy = s_probe_samples[i][1];
            uint16_t expected = bg;
            uint8_t raw_a = 0;
            if (!render_fast_probe_expected(ctx, tex, src, dest, origin, -rot_design,
                                            tint_a, bg, sx, sy, &expected, &raw_a,
                                            NULL)) {
                samples_checked++;
                continue;
            }
            samples_checked++;
            const uint16_t actual = target[(size_t)sy * PROBE_W + (size_t)sx];
            const unsigned d = probe_diff565(actual, expected, NULL);
            if (d == 0u) samples_ok++;
            if (d > max_err) max_err = d;
        }
        const bool ok = samples_ok == samples_checked &&
                        after.fallback == before.fallback;
        if (!ok) *all_ok = false;
        probe_log_item(cases[ci].item, &timing, ok, max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=%s alpha=%u bg=0x%04x samples=%u/%u "
                 "fallback_delta=%lu draws_delta=%lu",
                 cases[ci].item, (unsigned)tint_a, (unsigned)bg, samples_ok,
                 samples_checked, (unsigned long)(after.fallback - before.fallback),
                 (unsigned long)(after.draws - before.draws));
    }

    render_fast_probe_end(ctx);
    ctx->coverage_mode = saved_coverage;
    ctx->cam_x = saved_cam_x;
    ctx->cam_y = saved_cam_y;
}

/* ---------------- 5: fullscreen alpha texture blend ---------------- */

static void probe_fullscreen(render_ctx_t *ctx, uint16_t *target, bool *all_ok)
{
    if (!ctx || !target) {
        *all_ok = false;
        return;
    }
    const bool saved_coverage = ctx->coverage_mode;
    const int saved_cam_x = ctx->cam_x, saved_cam_y = ctx->cam_y;
    ctx->coverage_mode = false;
    ctx->cam_x = 0;
    ctx->cam_y = 0;
    if (!render_fast_probe_begin(ctx, target, PROBE_W, PROBE_H, PROBE_W)) {
        *all_ok = false;
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=fullscreen probe_begin_failed");
        ctx->coverage_mode = saved_coverage;
        ctx->cam_x = saved_cam_x;
        ctx->cam_y = saved_cam_y;
        return;
    }

    const struct {
        const char *item;
        Texture2D tex;
        Rectangle src;
        float alpha;
    } cases[3] = {
        {"fullscreen_soft_095", ctx->fx.atlas.texture,
         ctx->fx_src[APP_RENDER_FX_SOFT], 0.95f},
        {"fullscreen_scrim_060", ctx->fx.atlas.texture,
         ctx->fx_src[APP_RENDER_FX_SCRIM], 0.60f},
        {"fullscreen_glints_080", ctx->hero.atlas.texture,
         ctx->hero_src[APP_RENDER_HERO_GLINTS], 0.80f},
    };
    const uint16_t bg = 0x2104u;
    const Rectangle dest = {0.0f, 0.0f, (float)PROBE_W, (float)PROBE_H};
    const Vector2 origin = {0.0f, 0.0f};
    for (unsigned ci = 0; ci < 3u; ++ci) {
        const uint8_t tint_a = r_a8(cases[ci].alpha);
        render_fast_stats_t before;
        render_fast_get_stats(ctx, &before);
        probe_timing_t timing;
        probe_timing_init(&timing);
        for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
            raylib_lite_rgb565_fill(target, bg, PROBE_PIXELS);
            const uint64_t t0 = probe_now_us();
            r_draw_fullscreen(ctx, cases[ci].tex, cases[ci].src, cases[ci].alpha);
            probe_timing_add(&timing, t0, probe_now_us());
        }
        render_fast_stats_t after;
        render_fast_get_stats(ctx, &after);
        unsigned max_err = 0;
        unsigned samples_ok = 0, samples_checked = 0;
        for (unsigned i = 0; i < PROBE_SAMPLE_COUNT; ++i) {
            const int sx = s_probe_samples[i][0], sy = s_probe_samples[i][1];
            uint16_t expected = bg;
            uint8_t raw_a = 0;
            if (!render_fast_probe_expected(ctx, cases[ci].tex, cases[ci].src, dest,
                                            origin, 0.0f, tint_a, bg, sx, sy, &expected,
                                            &raw_a, NULL)) {
                samples_checked++;
                continue;
            }
            samples_checked++;
            const uint16_t actual = target[(size_t)sy * PROBE_W + (size_t)sx];
            const unsigned d = probe_diff565(actual, expected, NULL);
            if (d == 0u) samples_ok++;
            if (d > max_err) max_err = d;
        }
        const bool ok = samples_ok == samples_checked &&
                        after.fallback == before.fallback;
        if (!ok) *all_ok = false;
        probe_log_item(cases[ci].item, &timing, ok, max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=%s alpha_x100=%u tint_a=%u samples=%u/%u "
                 "fallback_delta=%lu draws_delta=%lu",
                 cases[ci].item, (unsigned)(cases[ci].alpha * 100.0f + 0.5f),
                 (unsigned)tint_a, samples_ok, samples_checked,
                 (unsigned long)(after.fallback - before.fallback),
                 (unsigned long)(after.draws - before.draws));
    }

    render_fast_probe_end(ctx);
    ctx->coverage_mode = saved_coverage;
    ctx->cam_x = saved_cam_x;
    ctx->cam_y = saved_cam_y;
}

/* ---------------- 6: sequential fullscreen LUT add pass ---------------- */

static inline uint16_t probe_lut_apply(uint16_t p, const uint8_t *lut)
{
    const uint8_t idx = (uint8_t)((p ^ (p >> 8)) & 0xffu);
    const unsigned off = lut[idx];
    unsigned r = probe_expand5((p >> 11) & 31u) + off;
    unsigned g = probe_expand6((p >> 5) & 63u) + off;
    unsigned b = probe_expand5(p & 31u) + off;
    return probe_pack565(r, g, b);
}

static void probe_lut_pass(uint16_t *fb, const uint8_t *lut, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        fb[i] = probe_lut_apply(fb[i], lut);
    }
}

static void probe_lut(render_ctx_t *ctx, uint16_t *target, bool *all_ok)
{
    (void)ctx;
    if (!target) {
        *all_ok = false;
        return;
    }
    uint8_t *lut = (uint8_t *)heap_caps_malloc(256u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!lut) {
        *all_ok = false;
        probe_fail_item("lut_add_pass");
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=lut_add_pass alloc_failed");
        return;
    }
    for (unsigned i = 0; i < 256u; ++i) {
        lut[i] = (uint8_t)((i * 29u + 7u) & 63u);
    }
    probe_pattern565(target, PROBE_PIXELS, 0x7777u);
    uint16_t expected[PROBE_SAMPLE_COUNT];
    size_t sample_idx[PROBE_SAMPLE_COUNT];
    for (unsigned i = 0; i < PROBE_SAMPLE_COUNT; ++i) {
        sample_idx[i] = ((size_t)s_probe_samples[i][1] * PROBE_W +
                         (size_t)s_probe_samples[i][0]);
        expected[i] = probe_lut_apply(target[sample_idx[i]], lut);
    }
    probe_lut_pass(target, lut, PROBE_PIXELS);
    unsigned max_err = 0;
    unsigned samples_ok = 0;
    for (unsigned i = 0; i < PROBE_SAMPLE_COUNT; ++i) {
        const unsigned d = probe_diff565(target[sample_idx[i]], expected[i], NULL);
        if (d == 0u) samples_ok++;
        if (d > max_err) max_err = d;
    }
    const bool correct = samples_ok == PROBE_SAMPLE_COUNT;
    probe_timing_t timing;
    probe_timing_init(&timing);
    for (uint32_t i = 0; i < PROBE_ITERS; ++i) {
        const uint64_t t0 = probe_now_us();
        probe_lut_pass(target, lut, PROBE_PIXELS);
        probe_timing_add(&timing, t0, probe_now_us());
    }
    const bool ok = correct;
    if (!ok) *all_ok = false;
    probe_log_item("lut_add_pass", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=lut_add_pass formula=lut8_add_expanded "
             "samples=%u/%u align64=%d",
             samples_ok, PROBE_SAMPLE_COUNT,
             ((uintptr_t)target & (PROBE_ALIGN - 1u)) == 0u);
    heap_caps_free(lut);
}

/* ================================================================
 * B. Candidate fast-kernel microbenchmarks
 * ================================================================ */

/* ---- row_span_sheen ---- */

typedef struct {
    int16_t y;
    int16_t x0;
    uint16_t count;
    uint32_t off;
} probe_row_span_t;

typedef struct {
    int16_t x;
    uint16_t state;
    uint32_t packed;
} probe_sheen_pix_t;

#define PROBE_SHEEN_SPAN_CAP 1024u

static void probe_band_row_span(int y, float w, float h, float dest_x, float dest_y,
                                float cs, float sn, int *out_x0, int *out_x1)
{
    int first = -1;
    int last = -1;
    for (int x = 0; x < PROBE_W; ++x) {
        const float dx = (float)x + 0.5f - dest_x;
        const float dy = (float)y + 0.5f - dest_y;
        const float lx = dx * cs + dy * sn + w * 0.5f;
        const float ly = -dx * sn + dy * cs + h * 0.5f;
        const bool inside = lx >= 0.0f && ly >= 0.0f && lx < w && ly < h;
        if (inside) {
            if (first < 0) first = x;
            last = x;
        } else if (first >= 0) {
            break;
        }
    }
    if (first >= 0) {
        *out_x0 = first;
        *out_x1 = last + 1;
    } else {
        *out_x0 = 0;
        *out_x1 = 0;
    }
}

static void probe_row_span_sheen(uint16_t *target, bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    bool tab_internal = false;
    int sheen_states = PROBE_SHEEN_STATES;
    uint8_t *tab = probe_build_state_tables_fit(PROBE_SHEEN_STATES, 4,
                                                PROBE_SEED_SHEEN, 23u, false,
                                                &tab_internal, &sheen_states);
    if (!tab) {
        probe_log_item("row_span_sheen", &timing, false, 0);
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=row_span_sheen alloc_table_failed");
        *all_ok = false;
        return;
    }
    probe_row_span_t *spans =
        (probe_row_span_t *)probe_alloc(PROBE_SHEEN_SPAN_CAP * sizeof(*spans));
    if (!spans) {
        heap_caps_free(tab);
        probe_log_item("row_span_sheen", &timing, false, 0);
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=row_span_sheen alloc_spans_failed");
        *all_ok = false;
        return;
    }
    /* Representative rest sheen geometry: two rotated bands at -34 deg,
     * clipped to 480x480 row spans (~production 39,684 canonical pixels). */
    struct {
        float w, h, cx, cy;
    } const bands[2] = {
        {860.0f, 52.0f, 240.0f, 240.0f},
        {800.0f, 16.0f, 240.0f, 300.0f},
    };
    float dest_x[2], dest_y[2];
    const float rad = 34.0f * 0.01745329252f;
    const float cs = cosf(rad), sn = sinf(rad);
    for (int b = 0; b < 2; ++b) {
        int nw = 0, nh = 0;
        probe_pil_bounds((int)bands[b].w, (int)bands[b].h, -34.0,
                         &nw, &nh);
        const double dx0 =
            probe_py_round((double)bands[b].cx - (double)nw * 0.5);
        const double dy0 =
            probe_py_round((double)bands[b].cy - (double)nh * 0.5);
        dest_x[b] = (float)(dx0 + (double)nw * 0.5);
        dest_y[b] = (float)(dy0 + (double)nh * 0.5);
    }
    uint32_t span_n = 0;
    uint32_t pix_n = 0;
    for (int y = 0; y < PROBE_H; ++y) {
        int x0[2], x1[2];
        for (int b = 0; b < 2; ++b) {
            probe_band_row_span(y, bands[b].w, bands[b].h, dest_x[b], dest_y[b],
                                cs, sn, &x0[b], &x1[b]);
        }
        /* Emit in ascending x order (bands are disjoint for this geometry). */
        for (int pass = 0; pass < 2; ++pass) {
            int pick = -1;
            for (int b = 0; b < 2; ++b) {
                if (x1[b] <= x0[b]) continue;
                if (pick < 0 || x0[b] < x0[pick]) pick = b;
            }
            if (pick < 0) break;
            if (span_n >= PROBE_SHEEN_SPAN_CAP) break;
            probe_row_span_t *sp = &spans[span_n++];
            sp->y = (int16_t)y;
            sp->x0 = (int16_t)x0[pick];
            sp->count = (uint16_t)(x1[pick] - x0[pick]);
            sp->off = pix_n;
            pix_n += (uint32_t)sp->count;
            x1[pick] = x0[pick]; /* consumed */
        }
    }
    probe_sheen_pix_t *pix =
        (probe_sheen_pix_t *)probe_alloc((size_t)pix_n * sizeof(*pix));
    if (!pix) {
        heap_caps_free(spans);
        heap_caps_free(tab);
        probe_log_item("row_span_sheen", &timing, false, 0);
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=row_span_sheen alloc_pix_failed");
        *all_ok = false;
        return;
    }
    uint32_t gi = 0;
    for (uint32_t si = 0; si < span_n; ++si) {
        const probe_row_span_t *sp = &spans[si];
        for (uint32_t k = 0; k < sp->count; ++k) {
            const int x = (int)sp->x0 + (int)k;
            const unsigned st =
                (unsigned)((gi * 7u + (uint32_t)sp->y * 3u + (uint32_t)x) %
                           (uint32_t)sheen_states);
            pix[sp->off + k].x = (int16_t)x;
            pix[sp->off + k].state = (uint16_t)st;
            pix[sp->off + k].packed =
                probe_state_packed(st, PROBE_SEED_SHEEN, false);
            gi++;
        }
    }
    /* Correctness pass on a fresh pattern. */
    probe_pattern565(target, PROBE_PIXELS, PROBE_SEED_TARGET);
    for (uint32_t si = 0; si < span_n; ++si) {
        const probe_row_span_t *sp = &spans[si];
        const uint32_t base = (uint32_t)sp->y * (uint32_t)PROBE_W;
        for (uint32_t k = 0; k < sp->count; ++k) {
            const probe_sheen_pix_t *p = &pix[sp->off + k];
            const uint32_t idx = base + (uint32_t)p->x;
            const uint16_t v = target[idx];
            target[idx] = probe_state_blend_px(
                v, tab + (size_t)p->state * PROBE_STATE_BYTES);
        }
    }
    size_t mismatches = 0;
    unsigned max_err = 0;
    for (uint32_t si = 0; si < span_n; ++si) {
        const probe_row_span_t *sp = &spans[si];
        const uint32_t base = (uint32_t)sp->y * (uint32_t)PROBE_W;
        for (uint32_t k = 0; k < sp->count; ++k) {
            const probe_sheen_pix_t *p = &pix[sp->off + k];
            const uint32_t idx = base + (uint32_t)p->x;
            const uint16_t init = probe_pattern565_at(idx, PROBE_SEED_TARGET);
            const uint16_t exp =
                probe_overlay_blend_white(init, p->packed, 23u);
            if (target[idx] != exp) {
                mismatches++;
                const unsigned d = probe_diff565(target[idx], exp, NULL);
                if (d > max_err) max_err = d;
            }
        }
    }
    /* Timed row-span traversal (24 iterations). */
    for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
        const uint64_t t0 = probe_now_us();
        for (uint32_t si = 0; si < span_n; ++si) {
            const probe_row_span_t *sp = &spans[si];
            const uint32_t base = (uint32_t)sp->y * (uint32_t)PROBE_W;
            const probe_sheen_pix_t *row = pix + sp->off;
            for (uint32_t k = 0; k < sp->count; ++k) {
                const uint32_t idx = base + (uint32_t)row[k].x;
                target[idx] = probe_state_blend_px(
                    target[idx],
                    tab + (size_t)row[k].state * PROBE_STATE_BYTES);
            }
        }
        probe_timing_add(&timing, t0, probe_now_us());
    }
    const bool ok = mismatches == 0;
    if (!ok) *all_ok = false;
    probe_log_item("row_span_sheen", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=row_span_sheen pix=%lu spans=%lu states=%d ta=23 "
             "table_internal=%d pix_psram=1 mismatches=%lu max_err=%u",
             (unsigned long)pix_n, (unsigned long)span_n, sheen_states,
             tab_internal ? 1 : 0, (unsigned long)mismatches, max_err);
    heap_caps_free(pix);
    heap_caps_free(spans);
    heap_caps_free(tab);
}

/* ---- sparse_glint_vig ---- */

static void probe_sparse_glint_vig(uint16_t *target, bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    const size_t glint_bytes = (size_t)PROBE_W * PROBE_H;
    const size_t vig_bytes = 240u * 240u;
    const size_t idx_bytes = PROBE_SPARSE_PIXELS * sizeof(uint32_t);
    const size_t table_bytes =
        (size_t)(PROBE_GLINT_STATES + PROBE_VIG_STATES) * PROBE_STATE_BYTES;
    uint8_t *tabs = (uint8_t *)heap_caps_malloc(table_bytes,
                                                MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const bool tabs_internal = tabs != NULL;
    if (!tabs) tabs = probe_alloc(table_bytes);
    const size_t arena_bytes = glint_bytes + vig_bytes + idx_bytes + table_bytes;
    uint8_t *gmap = probe_alloc(glint_bytes);
    uint8_t *vmap = probe_alloc(vig_bytes);
    uint32_t *idx_list = (uint32_t *)probe_alloc(idx_bytes);
    if (!tabs || !gmap || !vmap || !idx_list) {
        if (tabs) heap_caps_free(tabs);
        if (gmap) heap_caps_free(gmap);
        if (vmap) heap_caps_free(vmap);
        if (idx_list) heap_caps_free(idx_list);
        probe_log_item("sparse_glint_vig", &timing, false, 0);
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=sparse_glint_vig alloc_failed "
                 "need=%lu internal_table=%d",
                 (unsigned long)arena_bytes, tabs_internal ? 1 : 0);
        *all_ok = false;
        return;
    }
    uint8_t *gtab = tabs;
    uint8_t *vtab = tabs + (size_t)PROBE_GLINT_STATES * PROBE_STATE_BYTES;
    for (int s = 0; s < PROBE_GLINT_STATES; ++s) {
        probe_fill_state_table(gtab + (size_t)s * PROBE_STATE_BYTES,
                               probe_state_packed((unsigned)s, PROBE_SEED_GLINT, true), 31u);
    }
    for (int s = 0; s < PROBE_VIG_STATES; ++s) {
        probe_fill_state_table(vtab + (size_t)s * PROBE_STATE_BYTES,
                               probe_state_packed((unsigned)s, PROBE_SEED_VIG, true), 242u);
    }
    for (int y = 0; y < PROBE_H; ++y) {
        for (int x = 0; x < PROBE_W; ++x) {
            unsigned id;
            if (((x * 3 + y * 7) & 127) == 0) {
                id = 0;
            } else {
                id = 1u + (((unsigned)x * 53u + (unsigned)y * 29u +
                            (unsigned)(x * y) * 3u) % 255u);
            }
            gmap[(size_t)y * PROBE_W + (size_t)x] = (uint8_t)id;
        }
    }
    for (int y = 0; y < 240; ++y) {
        for (int x = 0; x < 240; ++x) {
            unsigned id;
            if (((x * 5 + y * 3) & 63) == 0) {
                id = 0;
            } else {
                id = 1u + (((unsigned)x * 31u + (unsigned)y * 17u +
                            (unsigned)(x * y)) % 128u);
            }
            vmap[(size_t)y * 240u + (size_t)x] = (uint8_t)id;
        }
    }
    for (uint32_t i = 0; i < PROBE_SPARSE_PIXELS; ++i) {
        idx_list[i] = (uint32_t)(((uint64_t)i * (uint64_t)PROBE_PIXELS) /
                                 (uint64_t)PROBE_SPARSE_PIXELS);
    }
    /* One pass on a fresh pattern, then verify all touched pixels vs the
     * arithmetic Engine formula. */
    probe_pattern565(target, PROBE_PIXELS, PROBE_SEED_TARGET);
    for (uint32_t i = 0; i < PROBE_SPARSE_PIXELS; ++i) {
        const uint32_t idx = idx_list[i];
        const uint32_t y = idx / (uint32_t)PROBE_W;
        const uint32_t x = idx - y * (uint32_t)PROBE_W;
        uint16_t v = target[idx];
        const unsigned gid = gmap[idx];
        if (gid) v = probe_state_blend_px(v, gtab + (size_t)gid * PROBE_STATE_BYTES);
        const unsigned vid = vmap[(size_t)(y >> 1) * 240u + (size_t)(x >> 1)];
        if (vid) v = probe_state_blend_px(v, vtab + (size_t)vid * PROBE_STATE_BYTES);
        target[idx] = v;
    }
    size_t mismatches = 0;
    unsigned max_err = 0;
    for (uint32_t i = 0; i < PROBE_SPARSE_PIXELS; ++i) {
        const uint32_t idx = idx_list[i];
        const uint32_t y = idx / (uint32_t)PROBE_W;
        const uint32_t x = idx - y * (uint32_t)PROBE_W;
        uint16_t exp = probe_pattern565_at(idx, PROBE_SEED_TARGET);
        const unsigned gid = gmap[idx];
        if (gid) {
            exp = probe_overlay_blend_white(
                exp, probe_state_packed(gid, PROBE_SEED_GLINT, true), 31u);
        }
        const unsigned vid = vmap[(size_t)(y >> 1) * 240u + (size_t)(x >> 1)];
        if (vid) {
            exp = probe_overlay_blend_white(
                exp, probe_state_packed(vid, PROBE_SEED_VIG, true), 242u);
        }
        if (target[idx] != exp) {
            mismatches++;
            const unsigned d = probe_diff565(target[idx], exp, NULL);
            if (d > max_err) max_err = d;
        }
    }
    for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
        const uint64_t t0 = probe_now_us();
        for (uint32_t i = 0; i < PROBE_SPARSE_PIXELS; ++i) {
            const uint32_t idx = idx_list[i];
            const uint32_t y = idx / (uint32_t)PROBE_W;
            const uint32_t x = idx - y * (uint32_t)PROBE_W;
            uint16_t v = target[idx];
            const unsigned gid = gmap[idx];
            if (gid) {
                v = probe_state_blend_px(v, gtab + (size_t)gid * PROBE_STATE_BYTES);
            }
            const unsigned vid = vmap[(size_t)(y >> 1) * 240u + (size_t)(x >> 1)];
            if (vid) {
                v = probe_state_blend_px(v, vtab + (size_t)vid * PROBE_STATE_BYTES);
            }
            target[idx] = v;
        }
        probe_timing_add(&timing, t0, probe_now_us());
    }
    const bool ok = mismatches == 0;
    if (!ok) *all_ok = false;
    probe_log_item("sparse_glint_vig", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=sparse_glint_vig pixels=%u glint_states=%d(%u) "
             "vig_states=%d(%u) ta_glint=31 ta_vig=242 maps_psram=1 table_internal=%d "
             "arena_bytes=%lu mismatches=%lu max_err=%u",
             (unsigned)PROBE_SPARSE_PIXELS, PROBE_GLINT_STATES, PROBE_GLINT_STATES,
             PROBE_VIG_STATES, PROBE_VIG_STATES, tabs_internal ? 1 : 0,
             (unsigned long)arena_bytes, (unsigned long)mismatches, max_err);
    heap_caps_free(tabs);
    heap_caps_free(gmap);
    heap_caps_free(vmap);
    heap_caps_free(idx_list);
}

/* ---- wide_glint_pair_v2 (480x480 u16 map paired scan) ---- */

#define PROBE_WIDE_STATES 1024u
#define PROBE_WIDE_TABLE_STATES 512u
#define PROBE_WIDE_RARE 0xffffu

static inline uint32_t probe_wide_rare_packed(int x, int y)
{
    const unsigned s = 2000u + ((((unsigned)x * 13u + (unsigned)y * 7u) & 63u));
    return probe_state_packed(s, PROBE_SEED_GLINT, true);
}

static inline uint16_t probe_wide_apply(const uint8_t *tab, unsigned ta, int x, int y,
                                        uint32_t id, uint16_t dst)
{
    if (id == PROBE_WIDE_RARE) {
        return probe_overlay_blend_white(dst, probe_wide_rare_packed(x, y), ta);
    }
    if ((int)id <= (int)PROBE_WIDE_TABLE_STATES) {
        return probe_state_blend_px(
            dst, tab + (size_t)(id - 1u) * PROBE_STATE_BYTES);
    }
    return probe_overlay_blend_white(
        dst, probe_state_packed(id, PROBE_SEED_GLINT, true), ta);
}

static void probe_wide_glint_pair(uint16_t *target, bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    const unsigned ta = 31u;
    const size_t map_bytes = PROBE_PIXELS * sizeof(uint16_t);
    const size_t tab_bytes = (size_t)PROBE_WIDE_TABLE_STATES * PROBE_STATE_BYTES;
    uint16_t *map = (uint16_t *)probe_alloc(map_bytes);
    uint8_t *tab = probe_alloc(tab_bytes);
    if (!map || !tab || ((uintptr_t)target & 3u) != 0u) {
        if (map) heap_caps_free(map);
        if (tab) heap_caps_free(tab);
        probe_log_item("wide_glint_pair_v2", &timing, false, 0);
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=wide_glint_pair_v2 alloc_or_align_failed "
                 "arena_bytes=%lu", (unsigned long)(map_bytes + tab_bytes));
        *all_ok = false;
        return;
    }
    for (uint32_t s = 0; s < PROBE_WIDE_TABLE_STATES; ++s) {
        probe_fill_state_table(tab + (size_t)s * PROBE_STATE_BYTES,
                               probe_state_packed(s + 1u, PROBE_SEED_GLINT, true), ta);
    }
    size_t rare_px = 0;
    for (int y = 0; y < PROBE_H; ++y) {
        for (int x = 0; x < PROBE_W; ++x) {
            uint32_t id;
            if (((x * 11 + y * 7) & 127) == 0) {
                id = 0;
            } else {
                const unsigned h = (unsigned)x * 47u + (unsigned)y * 31u +
                                   (unsigned)(x * y) * 5u;
                if (((h >> 4) ^ (h >> 8)) & 7u) {
                    id = PROBE_WIDE_RARE;
                    rare_px++;
                } else {
                    id = 1u + (h % PROBE_WIDE_STATES);
                }
            }
            map[(size_t)y * PROBE_W + (size_t)x] = (uint16_t)id;
        }
    }
    probe_pattern565(target, PROBE_PIXELS, PROBE_SEED_TARGET);
    for (int y = 0; y < PROBE_H; ++y) {
        const uint16_t *mrow = map + (size_t)y * PROBE_W;
        uint16_t *dst = target + (size_t)y * PROBE_W;
        for (int x = 0; x < PROBE_W; x += 2) {
            uint32_t ids;
            memcpy(&ids, mrow + x, sizeof(ids));
            const uint32_t id0 = ids & 0xffffu, id1 = ids >> 16;
            if (!(id0 | id1)) continue;
            uint32_t d2;
            memcpy(&d2, dst + x, sizeof(d2));
            uint16_t o0 = (uint16_t)d2, o1 = (uint16_t)(d2 >> 16);
            if (id0 && id0 == id1 && id0 != PROBE_WIDE_RARE &&
                id0 <= PROBE_WIDE_TABLE_STATES) {
                const uint8_t *t = tab + (size_t)(id0 - 1u) * PROBE_STATE_BYTES;
                o0 = probe_state_blend_px(o0, t);
                o1 = probe_state_blend_px(o1, t);
            } else {
                if (id0) o0 = probe_wide_apply(tab, ta, x, y, id0, o0);
                if (id1) o1 = probe_wide_apply(tab, ta, x + 1, y, id1, o1);
            }
            d2 = (uint32_t)o0 | ((uint32_t)o1 << 16);
            memcpy(dst + x, &d2, sizeof(d2));
        }
    }
    size_t mismatches = 0;
    unsigned max_err = 0;
    for (int y = 0; y < PROBE_H; ++y) {
        const uint16_t *mrow = map + (size_t)y * PROBE_W;
        const uint16_t *drow = target + (size_t)y * PROBE_W;
        for (int x = 0; x < PROBE_W; ++x) {
            const uint32_t idx = (uint32_t)y * PROBE_W + (uint32_t)x;
            uint16_t exp = probe_pattern565_at(idx, PROBE_SEED_TARGET);
            const uint32_t id = mrow[x];
            if (id) {
                const uint32_t packed = (id == PROBE_WIDE_RARE)
                    ? probe_wide_rare_packed(x, y)
                    : probe_state_packed(id, PROBE_SEED_GLINT, true);
                exp = probe_overlay_blend_white(exp, packed, ta);
            }
            if (drow[x] != exp) {
                mismatches++;
                const unsigned d = probe_diff565(drow[x], exp, NULL);
                if (d > max_err) max_err = d;
            }
        }
    }
    for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
        const uint64_t t0 = probe_now_us();
        for (int y = 0; y < PROBE_H; ++y) {
            const uint16_t *mrow = map + (size_t)y * PROBE_W;
            uint16_t *dst = target + (size_t)y * PROBE_W;
            for (int x = 0; x < PROBE_W; x += 2) {
                uint32_t ids;
                memcpy(&ids, mrow + x, sizeof(ids));
                const uint32_t id0 = ids & 0xffffu, id1 = ids >> 16;
                if (!(id0 | id1)) continue;
                uint32_t d2;
                memcpy(&d2, dst + x, sizeof(d2));
                uint16_t o0 = (uint16_t)d2, o1 = (uint16_t)(d2 >> 16);
                if (id0 && id0 == id1 && id0 != PROBE_WIDE_RARE &&
                    id0 <= PROBE_WIDE_TABLE_STATES) {
                    const uint8_t *t = tab + (size_t)(id0 - 1u) * PROBE_STATE_BYTES;
                    o0 = probe_state_blend_px(o0, t);
                    o1 = probe_state_blend_px(o1, t);
                } else {
                    if (id0) o0 = probe_wide_apply(tab, ta, x, y, id0, o0);
                    if (id1) o1 = probe_wide_apply(tab, ta, x + 1, y, id1, o1);
                }
                d2 = (uint32_t)o0 | ((uint32_t)o1 << 16);
                memcpy(dst + x, &d2, sizeof(d2));
            }
        }
        probe_timing_add(&timing, t0, probe_now_us());
    }
    const bool ok = mismatches == 0;
    if (!ok) *all_ok = false;
    probe_log_item("wide_glint_pair_v2", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=wide_glint_pair_v2 pixels=%lu states=%u(%u) "
             "ta=31 rare_px=%lu map=480x480_u16_psram table_psram=1 pair=1 "
             "mismatches=%lu max_err=%u",
             (unsigned long)PROBE_PIXELS, PROBE_WIDE_STATES,
             PROBE_WIDE_TABLE_STATES, (unsigned long)rare_px,
             (unsigned long)mismatches, max_err);
    heap_caps_free(map);
    heap_caps_free(tab);
}

/* ---- fullscreen_state_overlay ---- */

static void probe_fullscreen_state_overlay(uint16_t *target, bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    uint8_t *map = probe_alloc(240u * 240u);
    bool tab_internal = false;
    int fs_states = PROBE_FS_STATES;
    uint16_t *tab = probe_build_state_tables16_fit(PROBE_FS_STATES, 4,
                                                   PROBE_SEED_FS, 242u, true,
                                                   &tab_internal, &fs_states);
    if (!map || !tab) {
        if (map) heap_caps_free(map);
        if (tab) heap_caps_free(tab);
        probe_log_item("fullscreen_state_overlay", &timing, false, 0);
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=fullscreen_state_overlay alloc_failed");
        *all_ok = false;
        return;
    }
    for (int y = 0; y < 240; ++y) {
        for (int x = 0; x < 240; ++x) {
            unsigned id;
            if (((x * 7 + y * 11) & 15) == 0) {
                id = 0;
            } else {
                id = 1u + (((unsigned)x * 13u + (unsigned)y * 29u +
                            (unsigned)(x * y)) % (unsigned)(fs_states - 1));
            }
            map[(size_t)y * 240u + (size_t)x] = (uint8_t)id;
        }
    }
    probe_pattern565(target, PROBE_PIXELS, PROBE_SEED_TARGET);
    for (int y = 0; y < PROBE_H; ++y) {
        const uint8_t *m = map + (size_t)(y >> 1) * 240u;
        uint16_t *d = target + (size_t)y * PROBE_W;
        for (int x = 0; x < PROBE_W; ++x) {
            const unsigned id = m[x >> 1];
            if (id) {
                d[x] = probe_state_blend_px16(
                    d[x], tab + (size_t)id * PROBE_STATE16_ENTRIES);
            }
        }
    }
    size_t mismatches = 0;
    unsigned max_err = 0;
    for (int y = 0; y < PROBE_H; ++y) {
        const uint8_t *m = map + (size_t)(y >> 1) * 240u;
        const uint16_t *d = target + (size_t)y * PROBE_W;
        for (int x = 0; x < PROBE_W; ++x) {
            const uint32_t idx = (uint32_t)y * PROBE_W + (uint32_t)x;
            const unsigned id = m[x >> 1];
            const uint16_t init = probe_pattern565_at(idx, PROBE_SEED_TARGET);
            const uint16_t exp = id ? probe_overlay_blend_white(
                init, probe_state_packed(id, PROBE_SEED_FS, true), 242u)
                                    : init;
            if (d[x] != exp) {
                mismatches++;
                const unsigned diff = probe_diff565(d[x], exp, NULL);
                if (diff > max_err) max_err = diff;
            }
        }
    }
    for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
        const uint64_t t0 = probe_now_us();
        for (int y = 0; y < PROBE_H; ++y) {
            const uint8_t *m = map + (size_t)(y >> 1) * 240u;
            uint16_t *d = target + (size_t)y * PROBE_W;
            for (int x = 0; x < PROBE_W; ++x) {
                const unsigned id = m[x >> 1];
                if (id) {
                    d[x] = probe_state_blend_px16(
                        d[x], tab + (size_t)id * PROBE_STATE16_ENTRIES);
                }
            }
        }
        probe_timing_add(&timing, t0, probe_now_us());
    }
    const bool ok = mismatches == 0;
    if (!ok) *all_ok = false;
    probe_log_item("fullscreen_state_overlay", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=fullscreen_state_overlay pixels=%lu states=%d "
             "ta=242 map=240x240_u8_psram table_internal=%d format=table16_b256 "
             "stride=256 mismatches=%lu max_err=%u",
             (unsigned long)PROBE_PIXELS, fs_states, tab_internal ? 1 : 0,
             (unsigned long)mismatches, max_err);

    /* v2 production kernel: each 240x240 map byte drives a 2x2 block via two
     * paired 32-bit destination load/stores with one shared state table. */
    if (((uintptr_t)target & 3u) == 0u) {
        probe_timing_t timing2;
        probe_timing_init(&timing2);
        probe_pattern565(target, PROBE_PIXELS, PROBE_SEED_TARGET);
        for (int my = 0; my < 240; ++my) {
            const uint8_t *mrow = map + (size_t)my * 240u;
            uint16_t *r0 = target + (size_t)(2 * my) * PROBE_W;
            uint16_t *r1 = r0 + PROBE_W;
            for (int mx = 0; mx < 240; ++mx) {
                const unsigned id = mrow[mx];
                if (!id) continue;
                const uint16_t *t = tab + (size_t)id * PROBE_STATE16_ENTRIES;
                probe_state_blend_pair32_16(r0 + 2 * mx, t);
                probe_state_blend_pair32_16(r1 + 2 * mx, t);
            }
        }
        size_t mism2 = 0;
        unsigned max_err2 = 0;
        for (int y = 0; y < PROBE_H; ++y) {
            const uint8_t *m = map + (size_t)(y >> 1) * 240u;
            const uint16_t *d = target + (size_t)y * PROBE_W;
            for (int x = 0; x < PROBE_W; ++x) {
                const uint32_t idx = (uint32_t)y * PROBE_W + (uint32_t)x;
                const unsigned id = m[x >> 1];
                const uint16_t init = probe_pattern565_at(idx, PROBE_SEED_TARGET);
                const uint16_t exp = id ? probe_overlay_blend_white(
                    init, probe_state_packed(id, PROBE_SEED_FS, true), 242u)
                                       : init;
                if (d[x] != exp) {
                    mism2++;
                    const unsigned diff = probe_diff565(d[x], exp, NULL);
                    if (diff > max_err2) max_err2 = diff;
                }
            }
        }
        for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
            const uint64_t t0 = probe_now_us();
            for (int my = 0; my < 240; ++my) {
                const uint8_t *mrow = map + (size_t)my * 240u;
                uint16_t *r0 = target + (size_t)(2 * my) * PROBE_W;
                uint16_t *r1 = r0 + PROBE_W;
                for (int mx = 0; mx < 240; ++mx) {
                    const unsigned id = mrow[mx];
                    if (!id) continue;
                    const uint16_t *t = tab + (size_t)id * PROBE_STATE16_ENTRIES;
                    probe_state_blend_pair32_16(r0 + 2 * mx, t);
                    probe_state_blend_pair32_16(r1 + 2 * mx, t);
                }
            }
            probe_timing_add(&timing2, t0, probe_now_us());
        }
        const bool ok2 = mism2 == 0;
        if (!ok2) *all_ok = false;
        probe_log_item("fullscreen_state_overlay_v2", &timing2, ok2, max_err2);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=fullscreen_state_overlay_v2 pixels=%lu "
                 "states=%d ta=242 map=240x240_u8_psram kernel=2x2_pair32 "
                 "table_internal=%d format=table16_b256 stride=256 "
                 "mismatches=%lu max_err=%u",
                 (unsigned long)PROBE_PIXELS, fs_states,
                 tab_internal ? 1 : 0, (unsigned long)mism2, max_err2);
    } else {
        probe_fail_item("fullscreen_state_overlay_v2");
        *all_ok = false;
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=fullscreen_state_overlay_v2 unaligned_target");
    }
    heap_caps_free(map);
    heap_caps_free(tab);
}

/* ---- dark_fade_fullscreen ---- */

static void probe_dark_fade_fullscreen(uint16_t *target, bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    bool tab_internal = false;
    uint8_t *tab = probe_try_tables_info(PROBE_STATE_BYTES, &tab_internal);
    if (!tab) {
        probe_log_item("dark_fade_fullscreen", &timing, false, 0);
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=dark_fade_fullscreen alloc_failed");
        *all_ok = false;
        return;
    }
    const unsigned alpha = 128u;
    for (unsigned d = 0; d < 32u; ++d) {
        const uint16_t o = probe_prim_blend_black((uint16_t)(d << 11), alpha);
        tab[d] = (uint8_t)((o >> 11) & 31u);
    }
    for (unsigned d = 0; d < 64u; ++d) {
        const uint16_t o = probe_prim_blend_black((uint16_t)(d << 5), alpha);
        tab[32u + d] = (uint8_t)((o >> 5) & 63u);
    }
    for (unsigned d = 0; d < 32u; ++d) {
        const uint16_t o = probe_prim_blend_black((uint16_t)d, alpha);
        tab[96u + d] = (uint8_t)(o & 31u);
    }
    probe_pattern565(target, PROBE_PIXELS, PROBE_SEED_TARGET);
    for (size_t i = 0; i < PROBE_PIXELS; ++i) {
        const uint16_t v = target[i];
        target[i] = (uint16_t)(((unsigned)tab[v >> 11] << 11) |
                               ((unsigned)tab[32u + ((v >> 5) & 63u)] << 5) |
                               (unsigned)tab[96u + (v & 31u)]);
    }
    size_t mismatches = 0;
    unsigned max_err = 0;
    for (size_t i = 0; i < PROBE_PIXELS; ++i) {
        const uint16_t init = probe_pattern565_at(i, PROBE_SEED_TARGET);
        const uint16_t exp = probe_prim_blend_black(init, alpha);
        if (target[i] != exp) {
            mismatches++;
            const unsigned d = probe_diff565(target[i], exp, NULL);
            if (d > max_err) max_err = d;
        }
    }
    for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
        const uint64_t t0 = probe_now_us();
        for (size_t i = 0; i < PROBE_PIXELS; ++i) {
            const uint16_t v = target[i];
            target[i] = (uint16_t)(((unsigned)tab[v >> 11] << 11) |
                                   ((unsigned)tab[32u + ((v >> 5) & 63u)] << 5) |
                                   (unsigned)tab[96u + (v & 31u)]);
        }
        probe_timing_add(&timing, t0, probe_now_us());
    }
    const bool ok = mismatches == 0;
    if (!ok) *all_ok = false;
    probe_log_item("dark_fade_fullscreen", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=dark_fade_fullscreen alpha=%u formula="
             "primitive_black_single_state_table table_internal=%d mismatches=%lu "
             "max_err=%u",
             alpha, tab_internal ? 1 : 0, (unsigned long)mismatches, max_err);

    if (((uintptr_t)target & 3u) == 0u) {
        probe_timing_t timing2;
        probe_timing_init(&timing2);
        probe_pattern565(target, PROBE_PIXELS, PROBE_SEED_TARGET);
        for (size_t i = 0; i < PROBE_PIXELS; i += 2u) {
            probe_state_blend_pair32(target + i, tab);
        }
        size_t mism2 = 0;
        unsigned max_err2 = 0;
        for (size_t i = 0; i < PROBE_PIXELS; ++i) {
            const uint16_t init = probe_pattern565_at(i, PROBE_SEED_TARGET);
            const uint16_t exp = probe_prim_blend_black(init, alpha);
            if (target[i] != exp) {
                mism2++;
                const unsigned d = probe_diff565(target[i], exp, NULL);
                if (d > max_err2) max_err2 = d;
            }
        }
        for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
            const uint64_t t0 = probe_now_us();
            for (size_t i = 0; i < PROBE_PIXELS; i += 2u) {
                probe_state_blend_pair32(target + i, tab);
            }
            probe_timing_add(&timing2, t0, probe_now_us());
        }
        const bool ok2 = mism2 == 0;
        if (!ok2) *all_ok = false;
        probe_log_item("dark_fade_fullscreen_v2", &timing2, ok2, max_err2);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=dark_fade_fullscreen_v2 alpha=%u "
                 "kernel=pair32_single_state_table table_internal=%d mismatches=%lu "
                 "max_err=%u",
                 alpha, tab_internal ? 1 : 0, (unsigned long)mism2, max_err2);
    } else {
        probe_fail_item("dark_fade_fullscreen_v2");
        *all_ok = false;
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=dark_fade_fullscreen_v2 unaligned_target");
    }
    heap_caps_free(tab);
}

/* ---- vig_dark_composed (production render_fast_draw_vignette_dark) ---- */

static void probe_vig_dark_composed(render_ctx_t *ctx, uint16_t *target, bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    if (!ctx || !target) {
        probe_log_item("vig_dark_composed", &timing, false, 0);
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=vig_dark_composed no_target");
        *all_ok = false;
        return;
    }
    if (!render_fast_probe_begin(ctx, target, PROBE_W, PROBE_H, PROBE_W)) {
        probe_log_item("vig_dark_composed", &timing, false, 0);
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=vig_dark_composed probe_begin_failed");
        *all_ok = false;
        return;
    }
    const unsigned dark_a = 128u;
    const uint16_t seed = PROBE_SEED_TARGET;
    const Rectangle dest = {0.0f, 0.0f, (float)PROBE_W, (float)PROBE_H};
    const Vector2 origin = {0.0f, 0.0f};
    const Rectangle vsrc = ctx->fx_src[APP_RENDER_FX_VIGNETTE];
    probe_pattern565(target, PROBE_PIXELS, seed);
    const bool call_ok =
        render_fast_draw_vignette_dark(ctx, (uint8_t)dark_a);
    unsigned samples_ok = 0, max_err = 0, mismatches = 0;
    if (call_ok) {
        for (unsigned si = 0; si < PROBE_SAMPLE_COUNT; ++si) {
            const int x = s_probe_samples[si][0], y = s_probe_samples[si][1];
            const uint32_t idx = (uint32_t)y * PROBE_W + (uint32_t)x;
            const uint16_t bg = probe_pattern565_at(idx, seed);
            uint16_t vig_exp = bg;
            uint8_t raw_a = 0;
            if (!render_fast_probe_expected(ctx, ctx->fx.atlas.texture, vsrc, dest,
                                            origin, 0.0f, 242u, bg, x, y, &vig_exp,
                                            &raw_a, NULL)) {
                continue;
            }
            const uint16_t exp = probe_prim_blend_black(vig_exp, dark_a);
            const uint16_t got = target[idx];
            const unsigned d = probe_diff565(got, exp, NULL);
            if (d == 0u) samples_ok++;
            else mismatches++;
            if (d > max_err) max_err = d;
        }
    }
    bool ok = call_ok && samples_ok == PROBE_SAMPLE_COUNT;
    if (call_ok) {
        for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
            const uint64_t t0 = probe_now_us();
            const bool r = render_fast_draw_vignette_dark(ctx, (uint8_t)dark_a);
            probe_timing_add(&timing, t0, probe_now_us());
            if (!r) {
                ok = false;
                break;
            }
        }
    }
    render_fast_probe_end(ctx);
    if (!ok) *all_ok = false;
    probe_log_item("vig_dark_composed", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=vig_dark_composed kernel=vig242_dark128_2x2 "
             "map=240x240_u8_psram table_internal=1 samples=%u/%u mismatches=%u "
             "max_err=%u",
             samples_ok, PROBE_SAMPLE_COUNT, mismatches, max_err);
}

/* ---- pose kernels (identity / rot3 / fused3) ---- */

typedef struct {
    int32_t A, B, C, D, E, F; /* Q16.16 fixed-point inverse mapping */
    double dest_x, dest_y;
    double cs, sn, ox, oy, sw, sh, kf;
} probe_pose_xform_t;

static void probe_pose_xform_init(probe_pose_xform_t *xf, float cx, float cy,
                                  float size, float rot_design)
{
    const int k = (int)lroundf(size);
    int nw = k, nh = k;
    probe_pil_bounds(k, k, (double)rot_design, &nw, &nh);
    const double dx0 = probe_py_round((double)cx - (double)nw * 0.5);
    const double dy0 = probe_py_round((double)cy - (double)nh * 0.5);
    const double dest_x = dx0 + (double)nw * 0.5;
    const double dest_y = dy0 + (double)nh * 0.5;
    const float rotation = -rot_design;
    const float rad = rotation * 0.01745329252f;
    const float csf = cosf(rad);
    const float snf = sinf(rad);
    const double cs = (double)csf, sn = (double)snf;
    const double ox = (double)k * 0.5, oy = (double)k * 0.5;
    const double sw = (double)k, sh = (double)k, kf = (double)k;
    xf->dest_x = dest_x;
    xf->dest_y = dest_y;
    xf->cs = cs;
    xf->sn = sn;
    xf->ox = ox;
    xf->oy = oy;
    xf->sw = sw;
    xf->sh = sh;
    xf->kf = kf;
    const double A = cs * sw / kf;
    const double B = sn * sw / kf;
    const double C = ((0.5 - dest_x) * cs + (0.5 - dest_y) * sn + ox) * sw / kf;
    const double D = -sn * sh / kf;
    const double E = cs * sh / kf;
    const double F = (-(0.5 - dest_x) * sn + (0.5 - dest_y) * cs + oy) * sh / kf;
    xf->A = (int32_t)lround(A * 65536.0);
    xf->B = (int32_t)lround(B * 65536.0);
    xf->C = (int32_t)lround(C * 65536.0);
    xf->D = (int32_t)lround(D * 65536.0);
    xf->E = (int32_t)lround(E * 65536.0);
    xf->F = (int32_t)lround(F * 65536.0);
}

static inline uint16_t probe_pose_src_px(int x, int y)
{
    unsigned r = (unsigned)((x * 255) / (PROBE_POSE_SRC - 1));
    unsigned g = (unsigned)((y * 255) / (PROBE_POSE_SRC - 1));
    unsigned b = (unsigned)(((x + y) * 255) / (2 * (PROBE_POSE_SRC - 1)));
    if (((x ^ y) & 8) != 0) r ^= 0x40u;
    if (((x + y) & 16) != 0) g ^= 0x20u;
    return probe_pack565(r, g, b);
}

static uint16_t probe_pose_ref_px(const probe_pose_xform_t *xf, int x, int y,
                                  const uint16_t *src,
                                  const uint8_t *soft_map, const uint8_t *glint_map,
                                  const uint8_t *vig_map)
{
    const double dx = (double)x + 0.5 - xf->dest_x;
    const double dy = (double)y + 0.5 - xf->dest_y;
    const double lx = dx * xf->cs + dy * xf->sn + xf->ox;
    const double ly = -dx * xf->sn + dy * xf->cs + xf->oy;
    const int sx = (int)floor(lx * xf->sw / xf->kf);
    const int sy = (int)floor(ly * xf->sh / xf->kf);
    uint16_t v = ((unsigned)sx < (unsigned)PROBE_POSE_SRC &&
                  (unsigned)sy < (unsigned)PROBE_POSE_SRC)
                     ? src[(size_t)sy * PROBE_POSE_SRC + (size_t)sx]
                     : 0u;
    if (soft_map) {
        const unsigned id = soft_map[(size_t)(y >> 1) * 240u + (size_t)(x >> 1)];
        if (id) {
            v = probe_overlay_blend_white(
                v, probe_state_packed(id, PROBE_SEED_SOFT, true), 242u);
        }
    }
    if (glint_map) {
        const unsigned id = glint_map[(size_t)(y >> 1) * 240u + (size_t)(x >> 1)];
        if (id) {
            v = probe_overlay_blend_white(
                v, probe_state_packed(id, PROBE_SEED_GLINT, true), 31u);
        }
    }
    if (vig_map) {
        const unsigned id = vig_map[(size_t)(y >> 1) * 240u + (size_t)(x >> 1)];
        if (id) {
            v = probe_overlay_blend_white(
                v, probe_state_packed(id, PROBE_SEED_VIG, true), 242u);
        }
    }
    return v;
}

static void probe_pose_kernel_soft(const probe_pose_xform_t *xf, const uint16_t *src,
                                   uint16_t *dst, const uint8_t *soft_map,
                                   const uint8_t *soft_tab)
{
    for (int y = 0; y < PROBE_H; ++y) {
        int32_t ax = xf->B * y + xf->C;
        int32_t ay = xf->E * y + xf->F;
        uint16_t *drow = dst + (size_t)y * PROBE_W;
        const uint8_t *srow = soft_map + (size_t)(y >> 1) * 240u;
        for (int x = 0; x < PROBE_W; ++x) {
            const int sx = ax >> 16;
            const int sy = ay >> 16;
            ax += xf->A;
            ay += xf->D;
            uint16_t v = ((unsigned)sx < (unsigned)PROBE_POSE_SRC &&
                          (unsigned)sy < (unsigned)PROBE_POSE_SRC)
                             ? src[(size_t)sy * PROBE_POSE_SRC + (size_t)sx]
                             : 0u;
            const unsigned id = srow[x >> 1];
            if (id) {
                v = probe_state_blend_px(v, soft_tab + (size_t)id * PROBE_STATE_BYTES);
            }
            drow[x] = v;
        }
    }
}

static void probe_pose_kernel_fused3(const probe_pose_xform_t *xf, const uint16_t *src,
                                     uint16_t *dst, const uint8_t *soft_map,
                                     const uint8_t *soft_tab, const uint8_t *glint_map,
                                     const uint8_t *glint_tab, const uint8_t *vig_map,
                                     const uint8_t *vig_tab)
{
    for (int y = 0; y < PROBE_H; ++y) {
        int32_t ax = xf->B * y + xf->C;
        int32_t ay = xf->E * y + xf->F;
        uint16_t *drow = dst + (size_t)y * PROBE_W;
        const uint8_t *srow = soft_map + (size_t)(y >> 1) * 240u;
        const uint8_t *grow = glint_map + (size_t)(y >> 1) * 240u;
        const uint8_t *vrow = vig_map + (size_t)(y >> 1) * 240u;
        for (int x = 0; x < PROBE_W; ++x) {
            const int sx = ax >> 16;
            const int sy = ay >> 16;
            ax += xf->A;
            ay += xf->D;
            uint16_t v = ((unsigned)sx < (unsigned)PROBE_POSE_SRC &&
                          (unsigned)sy < (unsigned)PROBE_POSE_SRC)
                             ? src[(size_t)sy * PROBE_POSE_SRC + (size_t)sx]
                             : 0u;
            const unsigned sid = srow[x >> 1];
            if (sid) {
                v = probe_state_blend_px(v, soft_tab + (size_t)sid * PROBE_STATE_BYTES);
            }
            const unsigned gid = grow[x >> 1];
            if (gid) {
                v = probe_state_blend_px(v, glint_tab + (size_t)gid * PROBE_STATE_BYTES);
            }
            const unsigned vid = vrow[x >> 1];
            if (vid) {
                v = probe_state_blend_px(v, vig_tab + (size_t)vid * PROBE_STATE_BYTES);
            }
            drow[x] = v;
        }
    }
}

static inline bool probe_pose_fixed_safe_p(int32_t v, int32_t vmax, int32_t margin)
{
    if (v < margin || v > vmax) return false;
    const uint32_t frac = (uint32_t)v & ((1u << 20) - 1u);
    return frac >= (uint32_t)margin && frac <= (1u << 20) - (uint32_t)margin;
}

static void probe_pose_kernel_soft_q20(const probe_pose_xform_t *xf, const uint16_t *src,
                                       uint16_t *dst, const uint8_t *soft_map,
                                       const uint8_t *soft_tab)
{
    const int32_t scale = 1 << 20;
    const double sw = xf->sw, sh = xf->sh, kf = xf->kf;
    const int32_t Aq = (int32_t)llround(xf->cs * sw / kf * scale);
    const int32_t Bq = (int32_t)llround(xf->sn * sw / kf * scale);
    const int32_t Cq = (int32_t)llround(((0.5 - xf->dest_x) * xf->cs +
                                         (0.5 - xf->dest_y) * xf->sn + xf->ox) *
                                        sw / kf * scale);
    const int32_t Dq = (int32_t)llround(-xf->sn * sh / kf * scale);
    const int32_t Eq = (int32_t)llround(xf->cs * sh / kf * scale);
    const int32_t Fq = (int32_t)llround((-(0.5 - xf->dest_x) * xf->sn +
                                         (0.5 - xf->dest_y) * xf->cs + xf->oy) *
                                        sh / kf * scale);
    const int32_t margin = 4096;
    const int32_t maxx = (int32_t)(sw * scale) - margin;
    const int32_t maxy = (int32_t)(sh * scale) - margin;
    for (int y = 0; y < PROBE_H; ++y) {
        int32_t ax = (int32_t)((int64_t)Bq * (int64_t)y + (int64_t)Cq);
        int32_t ay = (int32_t)((int64_t)Eq * (int64_t)y + (int64_t)Fq);
        uint16_t *drow = dst + (size_t)y * PROBE_W;
        const uint8_t *mrow = soft_map + (size_t)(y >> 1) * 240u;
        for (int x = 0; x < PROBE_W; x += 2) {
            const int32_t ax0 = ax, ay0 = ay;
            const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
            const unsigned id = mrow[x >> 1];
            const uint8_t *tab = id ? soft_tab + (size_t)id * PROBE_STATE_BYTES : NULL;
            uint16_t v0, v1;
            if (probe_pose_fixed_safe_p(ax0, maxx, margin) &&
                probe_pose_fixed_safe_p(ay0, maxy, margin) &&
                probe_pose_fixed_safe_p(ax1, maxx, margin) &&
                probe_pose_fixed_safe_p(ay1, maxy, margin)) {
                const int sx0 = ax0 >> 20, sy0 = ay0 >> 20;
                const int sx1 = ax1 >> 20, sy1 = ay1 >> 20;
                v0 = src[(size_t)sy0 * PROBE_POSE_SRC + (size_t)sx0];
                v1 = src[(size_t)sy1 * PROBE_POSE_SRC + (size_t)sx1];
                if (tab) {
                    v0 = probe_state_blend_px(v0, tab);
                    v1 = probe_state_blend_px(v1, tab);
                }
            } else {
                v0 = probe_pose_ref_px(xf, x, y, src, soft_map, NULL, NULL);
                v1 = probe_pose_ref_px(xf, x + 1, y, src, soft_map, NULL, NULL);
            }
            const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
            memcpy(drow + x, &out, sizeof(out));
            ax += 2 * Aq;
            ay += 2 * Dq;
        }
    }
}

static void probe_pose_kernels(uint16_t *target, bool *all_ok)
{
    const size_t src_bytes = (size_t)PROBE_POSE_SRC * PROBE_POSE_SRC * sizeof(uint16_t);
    const size_t map_bytes = 240u * 240u;
    uint16_t *src = (uint16_t *)probe_alloc(src_bytes);
    uint8_t *soft_map = probe_alloc(map_bytes);
    uint8_t *glint_map = probe_alloc(map_bytes);
    uint8_t *vig_map = probe_alloc(map_bytes);
    const size_t soft_tab_bytes = (size_t)PROBE_SOFT_STATES * PROBE_STATE_BYTES;
    const size_t glint_tab_bytes = (size_t)PROBE_GLINT_STATES * PROBE_STATE_BYTES;
    const size_t vig_tab_bytes = (size_t)PROBE_VIG_STATES * PROBE_STATE_BYTES;
    uint8_t *tabs = probe_try_tables(soft_tab_bytes + glint_tab_bytes + vig_tab_bytes);
    if (!src || !soft_map || !glint_map || !vig_map || !tabs) {
        if (src) heap_caps_free(src);
        if (soft_map) heap_caps_free(soft_map);
        if (glint_map) heap_caps_free(glint_map);
        if (vig_map) heap_caps_free(vig_map);
        if (tabs) heap_caps_free(tabs);
        probe_fail_item("pose_kernel_identity");
        probe_fail_item("pose_kernel_rot3");
        probe_fail_item("pose_kernel_rot3_q20");
        probe_fail_item("pose_kernel_fused3");
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=pose_kernels alloc_failed src=%lu map=%lu",
                 (unsigned long)src_bytes, (unsigned long)map_bytes);
        *all_ok = false;
        return;
    }
    uint8_t *soft_tab = tabs;
    uint8_t *glint_tab = soft_tab + soft_tab_bytes;
    uint8_t *vig_tab = glint_tab + glint_tab_bytes;
    for (int s = 0; s < PROBE_SOFT_STATES; ++s) {
        probe_fill_state_table(soft_tab + (size_t)s * PROBE_STATE_BYTES,
                               probe_state_packed((unsigned)s, PROBE_SEED_SOFT, true), 242u);
    }
    for (int s = 0; s < PROBE_GLINT_STATES; ++s) {
        probe_fill_state_table(glint_tab + (size_t)s * PROBE_STATE_BYTES,
                               probe_state_packed((unsigned)s, PROBE_SEED_GLINT, true), 31u);
    }
    for (int s = 0; s < PROBE_VIG_STATES; ++s) {
        probe_fill_state_table(vig_tab + (size_t)s * PROBE_STATE_BYTES,
                               probe_state_packed((unsigned)s, PROBE_SEED_VIG, true), 242u);
    }
    for (int y = 0; y < PROBE_POSE_SRC; ++y) {
        for (int x = 0; x < PROBE_POSE_SRC; ++x) {
            src[(size_t)y * PROBE_POSE_SRC + (size_t)x] = probe_pose_src_px(x, y);
        }
    }
    for (int y = 0; y < 240; ++y) {
        for (int x = 0; x < 240; ++x) {
            unsigned sid;
            if (((x * 3 + y * 5) & 31) == 0) {
                sid = 0;
            } else {
                sid = 1u + (((unsigned)x * 17u + (unsigned)y * 23u +
                             (unsigned)(x * y)) % 28u);
            }
            soft_map[(size_t)y * 240u + (size_t)x] = (uint8_t)sid;
            unsigned vid;
            if (((x * 5 + y * 3) & 63) == 0) {
                vid = 0;
            } else {
                vid = 1u + (((unsigned)x * 31u + (unsigned)y * 17u +
                             (unsigned)(x * y)) % 128u);
            }
            vig_map[(size_t)y * 240u + (size_t)x] = (uint8_t)vid;
        }
    }
    for (int y = 0; y < 240; ++y) {
        for (int x = 0; x < 240; ++x) {
            unsigned gid;
            if (((x * 11 + y * 7) & 127) == 0) {
                gid = 0;
            } else {
                gid = 1u + (((unsigned)x * 47u + (unsigned)y * 31u +
                             (unsigned)(x * y) * 5u) % 255u);
            }
            glint_map[(size_t)y * 240u + (size_t)x] = (uint8_t)gid;
        }
    }

    struct {
        const char *item;
        float cx, cy, size, rot;
        bool fused3;
        const char *geom;
    } const cases[2] = {
        {"pose_kernel_identity", 240.0f, 240.0f, 480.0f, 0.0f, false,
         "identity_crop_480_to_480"},
        {"pose_kernel_rot3", 240.0f, 240.0f, 480.0f, -3.0f, false,
         "sway_pose_rot-3_cx240_cy240_size480"},
    };
    for (unsigned ci = 0; ci < 2u; ++ci) {
        probe_pose_xform_t xf;
        probe_pose_xform_init(&xf, cases[ci].cx, cases[ci].cy, cases[ci].size,
                              cases[ci].rot);
        probe_timing_t timing;
        probe_timing_init(&timing);
        for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
            const uint64_t t0 = probe_now_us();
            probe_pose_kernel_soft(&xf, src, target, soft_map, soft_tab);
            probe_timing_add(&timing, t0, probe_now_us());
        }
        unsigned max_err = 0;
        unsigned samples_ok = 0;
        for (unsigned si = 0; si < PROBE_SAMPLE_COUNT; ++si) {
            const int x = s_probe_samples[si][0], y = s_probe_samples[si][1];
            const uint16_t exp = probe_pose_ref_px(&xf, x, y, src, soft_map, NULL, NULL);
            const uint16_t got = target[(size_t)y * PROBE_W + (size_t)x];
            const unsigned d = probe_diff565(got, exp, NULL);
            if (d == 0u) samples_ok++;
            if (d > max_err) max_err = d;
        }
        const bool ok = samples_ok == PROBE_SAMPLE_COUNT;
        if (!ok) *all_ok = false;
        probe_log_item(cases[ci].item, &timing, ok, max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=%s mapping=Q16.16 geom=%s src=480x480_synth "
                 "soft_states=%d ta_soft=242 samples=%u/%u mismatches=%u max_err=%u",
                 cases[ci].item, cases[ci].geom, PROBE_SOFT_STATES, samples_ok,
                 PROBE_SAMPLE_COUNT, PROBE_SAMPLE_COUNT - samples_ok, max_err);
    }

    /* Q20.12 paired production sway pose kernel. */
    {
        probe_pose_xform_t xf;
        probe_pose_xform_init(&xf, 240.0f, 240.0f, 480.0f, -3.0f);
        probe_timing_t timing;
        probe_timing_init(&timing);
        for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
            const uint64_t t0 = probe_now_us();
            probe_pose_kernel_soft_q20(&xf, src, target, soft_map, soft_tab);
            probe_timing_add(&timing, t0, probe_now_us());
        }
        unsigned max_err = 0;
        unsigned samples_ok = 0;
        for (unsigned si = 0; si < PROBE_SAMPLE_COUNT; ++si) {
            const int x = s_probe_samples[si][0], y = s_probe_samples[si][1];
            const uint16_t exp = probe_pose_ref_px(&xf, x, y, src, soft_map, NULL, NULL);
            const uint16_t got = target[(size_t)y * PROBE_W + (size_t)x];
            const unsigned d = probe_diff565(got, exp, NULL);
            if (d == 0u) samples_ok++;
            if (d > max_err) max_err = d;
        }
        const bool ok = samples_ok == PROBE_SAMPLE_COUNT;
        if (!ok) *all_ok = false;
        probe_log_item("pose_kernel_rot3_q20", &timing, ok, max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=pose_kernel_rot3_q20 mapping=Q20.12_pair "
                 "geom=sway_pose_rot-3_cx240_cy240_size480 soft_states=%d ta_soft=242 "
                 "samples=%u/%u mismatches=%u max_err=%u",
                 PROBE_SOFT_STATES, samples_ok, PROBE_SAMPLE_COUNT,
                 PROBE_SAMPLE_COUNT - samples_ok, max_err);
    }

    /* Fused soft + glints(256) + vignette(129) on the rotated sway pose. */
    {
        probe_pose_xform_t xf;
        probe_pose_xform_init(&xf, 240.0f, 240.0f, 480.0f, -3.0f);
        probe_timing_t timing;
        probe_timing_init(&timing);
        for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
            const uint64_t t0 = probe_now_us();
            probe_pose_kernel_fused3(&xf, src, target, soft_map, soft_tab, glint_map,
                                     glint_tab, vig_map, vig_tab);
            probe_timing_add(&timing, t0, probe_now_us());
        }
        unsigned max_err = 0;
        unsigned samples_ok = 0;
        for (unsigned si = 0; si < PROBE_SAMPLE_COUNT; ++si) {
            const int x = s_probe_samples[si][0], y = s_probe_samples[si][1];
            const uint16_t exp = probe_pose_ref_px(&xf, x, y, src, soft_map,
                                                   glint_map, vig_map);
            const uint16_t got = target[(size_t)y * PROBE_W + (size_t)x];
            const unsigned d = probe_diff565(got, exp, NULL);
            if (d == 0u) samples_ok++;
            if (d > max_err) max_err = d;
        }
        const bool ok = samples_ok == PROBE_SAMPLE_COUNT;
        if (!ok) *all_ok = false;
        probe_log_item("pose_kernel_fused3", &timing, ok, max_err);
        ESP_LOGI(PROBE_TAG,
                 "flower_probe detail item=pose_kernel_fused3 mapping=Q16.16 "
                 "geom=sway_pose_rot-3_cx240_cy240_size480 soft_states=%d glint_states=%d "
                 "vig_states=%d glint_map=240x240_u8 vig_map=240x240_u8 ta=242,31,242 "
                 "map_reads=3 table_lookups=3 samples=%u/%u "
                 "mismatches=%u max_err=%u",
                 PROBE_SOFT_STATES, PROBE_GLINT_STATES, PROBE_VIG_STATES, samples_ok,
                 PROBE_SAMPLE_COUNT, PROBE_SAMPLE_COUNT - samples_ok, max_err);
    }

    heap_caps_free(src);
    heap_caps_free(soft_map);
    heap_caps_free(glint_map);
    heap_caps_free(vig_map);
    heap_caps_free(tabs);
}

/* ---- tap_flush_row_v2 (copy mid plate + 2x2 scrim in one row pass) ---- */

static void probe_tap_flush_row(uint16_t *target, bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    const unsigned ta = 153u;
    const size_t map_bytes = 240u * 240u;
    uint16_t *src = (uint16_t *)probe_alloc(PROBE_FRAME_BYTES);
    uint8_t *map = probe_alloc(map_bytes);
    bool tab_internal = false;
    int fs_states = PROBE_FS_STATES;
    uint8_t *tab = probe_build_state_tables_fit(PROBE_FS_STATES, 4,
                                                PROBE_SEED_FS, ta, true,
                                                &tab_internal, &fs_states);
    if (!src || !map || !tab || ((uintptr_t)target & 3u) != 0u) {
        if (src) heap_caps_free(src);
        if (map) heap_caps_free(map);
        if (tab) heap_caps_free(tab);
        probe_log_item("tap_flush_row_v2", &timing, false, 0);
        ESP_LOGE(PROBE_TAG,
                 "flower_probe detail item=tap_flush_row_v2 alloc_or_align_failed "
                 "arena=%lu", (unsigned long)(PROBE_FRAME_BYTES + map_bytes));
        *all_ok = false;
        return;
    }
    probe_pattern565(src, PROBE_PIXELS, 0xa11cu);
    for (int y = 0; y < 240; ++y) {
        for (int x = 0; x < 240; ++x) {
            unsigned id;
            if (((x * 7 + y * 11) & 15) == 0) {
                id = 0;
            } else {
                id = 1u + (((unsigned)x * 13u + (unsigned)y * 29u +
                            (unsigned)(x * y)) % (unsigned)(fs_states - 1));
            }
            map[(size_t)y * 240u + (size_t)x] = (uint8_t)id;
        }
    }
    probe_pattern565(target, PROBE_PIXELS, PROBE_SEED_TARGET);
    for (int my = 0; my < 240; ++my) {
        const uint8_t *mrow = map + (size_t)my * 240u;
        uint16_t *d0 = target + (size_t)(2 * my) * PROBE_W;
        uint16_t *d1 = d0 + PROBE_W;
        const uint16_t *s0 = src + (size_t)(2 * my) * PROBE_W;
        const uint16_t *s1 = s0 + PROBE_W;
        for (int mx = 0; mx < 240; ++mx) {
            uint16_t v0 = s0[2 * mx], v1 = s0[2 * mx + 1];
            uint16_t w0 = s1[2 * mx], w1 = s1[2 * mx + 1];
            const unsigned id = mrow[mx];
            if (id) {
                const uint8_t *t = tab + (size_t)id * PROBE_STATE_BYTES;
                v0 = probe_state_blend_px(v0, t);
                v1 = probe_state_blend_px(v1, t);
                w0 = probe_state_blend_px(w0, t);
                w1 = probe_state_blend_px(w1, t);
            }
            uint32_t p0 = (uint32_t)v0 | ((uint32_t)v1 << 16);
            uint32_t p1 = (uint32_t)w0 | ((uint32_t)w1 << 16);
            memcpy(d0 + 2 * mx, &p0, sizeof(p0));
            memcpy(d1 + 2 * mx, &p1, sizeof(p1));
        }
    }
    unsigned mismatches = 0, max_err = 0, samples_ok = 0;
    for (unsigned si = 0; si < PROBE_SAMPLE_COUNT; ++si) {
        const int x = s_probe_samples[si][0], y = s_probe_samples[si][1];
        const uint32_t idx = (uint32_t)y * PROBE_W + (uint32_t)x;
        uint16_t exp = probe_pattern565_at(idx, 0xa11cu);
        const unsigned id = map[(size_t)(y >> 1) * 240u + (size_t)(x >> 1)];
        if (id) {
            exp = probe_overlay_blend_white(
                exp, probe_state_packed(id, PROBE_SEED_FS, true), ta);
        }
        const unsigned d = probe_diff565(target[idx], exp, NULL);
        if (d == 0u) samples_ok++;
        else mismatches++;
        if (d > max_err) max_err = d;
    }
    for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
        const uint64_t t0 = probe_now_us();
        for (int my = 0; my < 240; ++my) {
            const uint8_t *mrow = map + (size_t)my * 240u;
            uint16_t *d0 = target + (size_t)(2 * my) * PROBE_W;
            uint16_t *d1 = d0 + PROBE_W;
            const uint16_t *s0 = src + (size_t)(2 * my) * PROBE_W;
            const uint16_t *s1 = s0 + PROBE_W;
            for (int mx = 0; mx < 240; ++mx) {
                uint16_t v0 = s0[2 * mx], v1 = s0[2 * mx + 1];
                uint16_t w0 = s1[2 * mx], w1 = s1[2 * mx + 1];
                const unsigned id = mrow[mx];
                if (id) {
                    const uint8_t *t = tab + (size_t)id * PROBE_STATE_BYTES;
                    v0 = probe_state_blend_px(v0, t);
                    v1 = probe_state_blend_px(v1, t);
                    w0 = probe_state_blend_px(w0, t);
                    w1 = probe_state_blend_px(w1, t);
                }
                uint32_t p0 = (uint32_t)v0 | ((uint32_t)v1 << 16);
                uint32_t p1 = (uint32_t)w0 | ((uint32_t)w1 << 16);
                memcpy(d0 + 2 * mx, &p0, sizeof(p0));
                memcpy(d1 + 2 * mx, &p1, sizeof(p1));
            }
        }
        probe_timing_add(&timing, t0, probe_now_us());
    }
    const bool ok = mismatches == 0 && samples_ok == PROBE_SAMPLE_COUNT;
    if (!ok) *all_ok = false;
    probe_log_item("tap_flush_row_v2", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=tap_flush_row_v2 pixels=%lu src=mid_plate "
             "copy+scrim ta=%u states=%d map=240x240_u8_psram table_internal=%d "
             "format=table8_b128 stride=128 kernel=2x2_pair32 "
             "samples=%u/%u mismatches=%u max_err=%u",
             (unsigned long)PROBE_PIXELS, ta, fs_states,
             tab_internal ? 1 : 0, samples_ok, PROBE_SAMPLE_COUNT,
             mismatches, max_err);
    heap_caps_free(src);
    heap_caps_free(map);
    heap_caps_free(tab);
}

/* ---- row_span_plate_restore ---- */

static void probe_row_span_plate_restore(render_ctx_t *ctx, uint16_t *target,
                                         bool *all_ok)
{
    probe_timing_t timing;
    probe_timing_init(&timing);
    uint16_t *plate = (uint16_t *)probe_alloc(PROBE_FRAME_BYTES);
    if (!plate) {
        probe_log_item("row_span_plate_restore", &timing, false, 0);
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=row_span_plate_restore alloc_failed");
        *all_ok = false;
        return;
    }
    probe_pattern565(plate, PROBE_PIXELS, 0xd00du);
    uint16_t *fb = NULL;
    size_t fstride = 0;
    const char *dst_src = "probe_target";
    if (ctx && render_fast_get_frame_target(ctx, &fb, &fstride) &&
        fstride == PROBE_W) {
        dst_src = "render_fast_target";
    } else {
        fb = target;
        fstride = PROBE_W;
    }
    for (uint32_t it = 0; it < PROBE_ITERS; ++it) {
        const uint64_t t0 = probe_now_us();
        for (uint32_t s = 0; s < PROBE_RESTORE_SPANS; ++s) {
            const uint32_t start = s * 2560u + (s % 7u) * 8u;
            raylib_lite_rgb565_copy(fb + start, plate + start,
                                    (size_t)PROBE_RESTORE_SPAN_PX);
        }
        probe_timing_add(&timing, t0, probe_now_us());
    }
    size_t mismatches = 0;
    unsigned max_err = 0;
    for (uint32_t s = 0; s < PROBE_RESTORE_SPANS; ++s) {
        const uint32_t start = s * 2560u + (s % 7u) * 8u;
        for (uint32_t k = 0; k < PROBE_RESTORE_SPAN_PX; ++k) {
            const uint32_t idx = start + k;
            if (fb[idx] != plate[idx]) {
                mismatches++;
                const unsigned d = probe_diff565(fb[idx], plate[idx], NULL);
                if (d > max_err) max_err = d;
            }
        }
    }
    const bool ok = mismatches == 0;
    if (!ok) *all_ok = false;
    probe_log_item("row_span_plate_restore", &timing, ok, max_err);
    ESP_LOGI(PROBE_TAG,
             "flower_probe detail item=row_span_plate_restore spans=%d span_px=%d "
             "total_px=%d copy=raylib_lite_rgb565_copy dst=%s align64=%d line=%lu "
             "mismatches=%lu max_err=%u",
             PROBE_RESTORE_SPANS, PROBE_RESTORE_SPAN_PX, PROBE_RESTORE_TOTAL, dst_src,
             ((uintptr_t)fb & 63u) == 0u,
             (unsigned long)esp_cache_get_line_size_by_addr(fb),
             (unsigned long)mismatches, max_err);
    if (dst_src[0] == 'r') {
        /* Leave the idle screen clean (OFF is pure black). */
        raylib_lite_rgb565_fill(fb, 0, PROBE_PIXELS);
    }
    heap_caps_free(plate);
}

/* ---- rest_merge_steady_v2 / rest_merge_tick_v2 ---- */

static void probe_rest_merge_v2(render_ctx_t *ctx, uint16_t *target, bool *all_ok)
{
    static const char *const names[2] = {
        "rest_merge_steady_v2", "rest_merge_tick_v2",
    };
    for (int mode = 0; mode < 2; ++mode) {
        probe_timing_t timing;
        probe_timing_init(&timing);
        render_fast_probe_merge_result_t res;
        memset(&res, 0, sizeof(res));
        const bool ran = ctx && target &&
            render_fast_probe_rest_merge_v2(ctx, target, mode, PROBE_ITERS, &res);
        if (!ran) {
            probe_log_item(names[mode], &timing, false, 0);
            ESP_LOGE(PROBE_TAG,
                     "flower_probe detail item=%s skipped kernel_unavailable",
                     names[mode]);
            *all_ok = false;
            continue;
        }
        timing.iters = res.iters;
        timing.min_us = res.min_us;
        timing.max_us = res.max_us;
        timing.sum_us = res.sum_us;
        if (!res.ok) *all_ok = false;
        probe_log_item(names[mode], &timing, res.ok, res.max_err);
        if (mode == 0) {
            ESP_LOGI(PROBE_TAG,
                     "flower_probe detail item=rest_merge_steady_v2 "
                     "kernel=span_pair32_v2 sheen_layers=2 sheen_px=%lu "
                     "vig=240x240_u8_psram prim_P=%lu pixels=%lu "
                     "mismatches=%lu max_err=%u",
                     (unsigned long)res.aux1, (unsigned long)res.aux0,
                     (unsigned long)res.pixels, (unsigned long)res.mismatches,
                     res.max_err);
        } else {
            ESP_LOGI(PROBE_TAG,
                     "flower_probe detail item=rest_merge_tick_v2 "
                     "kernel=span_run_pair32_v2 sheen_layers=2 "
                     "vig=240x240_u8_psram tick_entries=%lu tick_runs=%lu "
                     "pixels=%lu mismatches=%lu max_err=%u",
                     (unsigned long)res.aux0, (unsigned long)res.aux1,
                     (unsigned long)res.pixels, (unsigned long)res.mismatches,
                     res.max_err);
        }
    }
}

/* ---- sway_fuse_kernel / sway_petal_span (production Round-6 kernels) ---- */

static void probe_sway_kernels(render_ctx_t *ctx, uint16_t *target, bool *all_ok)
{
    {
        probe_timing_t timing;
        probe_timing_init(&timing);
        render_fast_probe_merge_result_t res;
        memset(&res, 0, sizeof(res));
        const bool ran = ctx && target &&
            render_fast_probe_sway_fuse(ctx, target, PROBE_ITERS, &res);
        if (!ran) {
            probe_log_item("sway_fuse_kernel", &timing, false, 0);
            ESP_LOGE(PROBE_TAG,
                     "flower_probe detail item=sway_fuse_kernel skipped "
                     "kernel_unavailable");
            *all_ok = false;
        } else {
            timing.iters = res.iters;
            timing.min_us = res.min_us;
            timing.max_us = res.max_us;
            timing.sum_us = res.sum_us;
            if (!res.ok) *all_ok = false;
            probe_log_item("sway_fuse_kernel", &timing, res.ok, res.max_err);
            ESP_LOGI(PROBE_TAG,
                     "flower_probe detail item=sway_fuse_kernel "
                     "kernel=pose_soft_glint41_sheen2_vig242 real_maps=1 "
                     "soft_map=1 glint_states=%lu vig_states=%lu pixels=%lu "
                     "mismatches=%lu max_err=%u",
                     (unsigned long)res.aux0, (unsigned long)res.aux1,
                     (unsigned long)res.pixels, (unsigned long)res.mismatches,
                     res.max_err);
        }
    }
    {
        static const char *const names[4] = {
            "sway_ablate_pose", "sway_ablate_glint",
            "sway_ablate_vig", "sway_ablate_full",
        };
        static const char *const kernels[4] = {
            "pose_soft", "pose_soft_global_glint41",
            "pose_soft_glint41_global_vig242",
            "pose_soft_glint41_sheen2_global_vig242",
        };
        for (int level = 0; level < 4; ++level) {
            probe_timing_t timing;
            probe_timing_init(&timing);
            render_fast_probe_merge_result_t res;
            memset(&res, 0, sizeof(res));
            const bool ran = ctx && target &&
                render_fast_probe_sway_ablate(ctx, target, level,
                                               PROBE_ABLATE_ITERS, &res);
            if (!ran) {
                probe_log_item(names[level], &timing, false, 0);
                ESP_LOGE(PROBE_TAG,
                         "flower_probe detail item=%s skipped kernel_unavailable",
                         names[level]);
                *all_ok = false;
            } else {
                timing.iters = res.iters;
                timing.min_us = res.min_us;
                timing.max_us = res.max_us;
                timing.sum_us = res.sum_us;
                if (!res.ok) *all_ok = false;
                probe_log_item(names[level], &timing, res.ok, res.max_err);
                ESP_LOGI(PROBE_TAG,
                         "flower_probe detail item=%s kernel=%s real_maps=1 "
                         "glint_states=%lu vig_states=%lu pixels=%lu "
                         "mismatches=%lu max_err=%u",
                         names[level], kernels[level],
                         (unsigned long)res.aux0, (unsigned long)res.aux1,
                         (unsigned long)res.pixels,
                         (unsigned long)res.mismatches, res.max_err);
            }
        }
    }
    {
        probe_timing_t timing;
        probe_timing_init(&timing);
        render_fast_probe_merge_result_t res;
        memset(&res, 0, sizeof(res));
        const bool ran = ctx && target &&
            render_fast_probe_glint_rare(ctx, target, PROBE_ITERS, &res);
        if (!ran) {
            probe_log_item("glint_rare_scan", &timing, false, 0);
            ESP_LOGE(PROBE_TAG,
                     "flower_probe detail item=glint_rare_scan skipped "
                     "kernel_unavailable");
            *all_ok = false;
        } else {
            timing.iters = res.iters;
            timing.min_us = res.min_us;
            timing.max_us = res.max_us;
            timing.sum_us = res.sum_us;
            if (!res.ok) *all_ok = false;
            probe_log_item("glint_rare_scan", &timing, res.ok, res.max_err);
            ESP_LOGI(PROBE_TAG,
                     "flower_probe detail item=glint_rare_scan "
                     "kernel=rare_packed_all_blend41 layout=rgb565_g8_a8 real_map=1 "
                     "rare_px=%lu table_states=%lu rare_states=%lu "
                     "mismatches=%lu max_err=%u",
                     (unsigned long)res.pixels, (unsigned long)res.aux0,
                     (unsigned long)res.aux1, (unsigned long)res.mismatches,
                     res.max_err);
        }
    }
    {
        probe_timing_t timing;
        probe_timing_init(&timing);
        render_fast_probe_merge_result_t res;
        memset(&res, 0, sizeof(res));
        const bool ran = ctx && target &&
            render_fast_probe_sway_petal(ctx, target, PROBE_ITERS, &res);
        if (!ran) {
            probe_log_item("sway_petal_span", &timing, false, 0);
            ESP_LOGE(PROBE_TAG,
                     "flower_probe detail item=sway_petal_span skipped "
                     "kernel_unavailable");
            *all_ok = false;
        } else {
            timing.iters = res.iters;
            timing.min_us = res.min_us;
            timing.max_us = res.max_us;
            timing.sum_us = res.sum_us;
            if (!res.ok) *all_ok = false;
            probe_log_item("sway_petal_span", &timing, res.ok, res.max_err);
            ESP_LOGI(PROBE_TAG,
                     "flower_probe detail item=sway_petal_span "
                     "kernel=canonical_span_petal real_tables=1 tables=%lu "
                     "best_px=%lu checked_px=%lu mismatches=%lu max_err=%u",
                     (unsigned long)res.aux0, (unsigned long)res.aux1,
                     (unsigned long)res.pixels, (unsigned long)res.mismatches,
                     res.max_err);
        }
    }
}

static void probe_new_kernels(render_ctx_t *ctx, uint16_t *target, bool *all_ok)
{
    probe_row_span_sheen(target, all_ok);
    vTaskDelay(1);
    probe_sparse_glint_vig(target, all_ok);
    vTaskDelay(1);
    probe_wide_glint_pair(target, all_ok);
    vTaskDelay(1);
    probe_fullscreen_state_overlay(target, all_ok);
    vTaskDelay(1);
    probe_dark_fade_fullscreen(target, all_ok);
    vTaskDelay(1);
    probe_vig_dark_composed(ctx, target, all_ok);
    vTaskDelay(1);
    probe_tap_flush_row(target, all_ok);
    vTaskDelay(1);
    probe_pose_kernels(target, all_ok);
    vTaskDelay(1);
    probe_row_span_plate_restore(ctx, target, all_ok);
    vTaskDelay(1);
    probe_rest_merge_v2(ctx, target, all_ok);
    vTaskDelay(1);
    probe_sway_kernels(ctx, target, all_ok);
}

bool flower_probe_run(app_game_handle_t game, struct render_ctx *render_ctx)
{
    render_ctx_t *ctx = (render_ctx_t *)render_ctx;
    if (ctx && game) render_fast_prepare_sway_petals(ctx, game);
    render_fast_diag_t diag;
    render_fast_get_diag(ctx, &diag);
    ESP_LOGI(PROBE_TAG,
             "flower_probe begin iters=%lu free_spiram=%lu free_internal=%lu "
             "rest_ready=%d sway_ready=%d post_ready=%d steady_ready=%d "
             "glint_states=%u vig_states=%u soft_states=%u scrim_states=%u "
             "sway_helper=%d",
             (unsigned long)PROBE_ITERS,
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             diag.rest_ready ? 1 : 0, diag.sway_ready ? 1 : 0,
             diag.post_ready ? 1 : 0, diag.steady_ready ? 1 : 0,
             (unsigned)diag.glint_states, (unsigned)diag.vig_states,
             (unsigned)diag.soft_states, (unsigned)diag.scrim_states,
             diag.sway_helper ? 1 : 0);
    bool all_ok = true;
    probe_pie_kernels(&all_ok);
    vTaskDelay(1);
    probe_ppa(&all_ok, ctx);
    vTaskDelay(1);

    /* Reuse the live framebuffer as the pixel-kernel target so the probe
     * stays within the post-Round-5 PSRAM headroom; fall back to a scratch
     * allocation only when no live target is available. */
    uint16_t *target = NULL;
    size_t target_stride = 0;
    bool target_alloc = false;
    if (ctx && render_fast_get_frame_target(ctx, &target, &target_stride) &&
        target_stride == PROBE_W) {
        target_alloc = false;
    } else {
        target = (uint16_t *)probe_alloc(PROBE_FRAME_BYTES);
        target_alloc = target != NULL;
    }
    if (target) {
        probe_hero_blit(ctx, target, &all_ok);
        vTaskDelay(1);
        probe_fullscreen(ctx, target, &all_ok);
        vTaskDelay(1);
        probe_lut(ctx, target, &all_ok);
        vTaskDelay(1);
        probe_new_kernels(ctx, target, &all_ok);
        if (target_alloc) {
            heap_caps_free(target);
        } else {
            /* Leave the idle screen clean (OFF is pure black). */
            raylib_lite_rgb565_fill(target, 0, PROBE_PIXELS);
        }
    } else {
        all_ok = false;
        static const char *const skipped[] = {
            "hero_blit_rot3_a255", "hero_blit_rot3_a128",
            "fullscreen_soft_095", "fullscreen_scrim_060", "fullscreen_glints_080",
            "lut_add_pass", "row_span_sheen", "sparse_glint_vig",
            "wide_glint_pair_v2", "fullscreen_state_overlay",
            "fullscreen_state_overlay_v2", "dark_fade_fullscreen",
            "dark_fade_fullscreen_v2", "vig_dark_composed", "tap_flush_row_v2",
            "pose_kernel_identity", "pose_kernel_rot3", "pose_kernel_rot3_q20",
            "pose_kernel_fused3", "row_span_plate_restore",
            "rest_merge_steady_v2", "rest_merge_tick_v2",
            "sway_fuse_kernel",
            "sway_ablate_pose", "sway_ablate_glint",
            "sway_ablate_vig", "sway_ablate_full",
            "sway_petal_span", "glint_rare_scan",
        };
        for (size_t i = 0; i < sizeof(skipped) / sizeof(skipped[0]); ++i) {
            probe_fail_item(skipped[i]);
        }
        ESP_LOGE(PROBE_TAG, "flower_probe detail item=scratch_alloc_failed");
    }
    ESP_LOGI(PROBE_TAG, "flower_probe done ok=%d", all_ok ? 1 : 0);
    return all_ok;
}
