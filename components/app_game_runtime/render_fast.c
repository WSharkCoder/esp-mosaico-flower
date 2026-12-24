// SPDX-License-Identifier: Apache-2.0
/* Fast software compositor for the v11 flower effect.
 *
 * Writes directly to the Engine framebuffer (or a precomposition target) with
 * the same pixel math as the Engine renderer:
 *  - identity blits use the Engine's exact rational sample_step() mapping;
 *  - rotated blits keep the Engine's per-pixel orientation test but restrict
 *    each scanline to the oriented bounding box's tight x-span, so large
 *    rotated quads (sheen strips, hero bouquet) do not visit empty corners;
 *  - alpha/tint blending reproduces texture_blend()/tint565()/primitive blend
 *    bit-exactly (integer-only, constant divisions);
 *  - solid fills use the Engine's primitive rectangle blend tables;
 *  - transparent texels are rejected before reading RGB.
 * The coverage-only layer keeps using the Engine path unchanged. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "private/render_internal.h"
#include "private/render_fast.h"
#include "raylib_lite_assets.h"
#include "raylib_lite_rgb565.h"

#define RF_PLATE_ALIGN 64u
#if defined(ESP_PLATFORM)
#include "driver/ppa.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
static void *rf_psram_alloc(size_t bytes)
{
    return heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}
static void *rf_psram_aligned_alloc(size_t bytes)
{
    if (!bytes) bytes = RF_PLATE_ALIGN;
    return heap_caps_aligned_alloc(RF_PLATE_ALIGN, bytes,
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}
static void rf_psram_free(void *ptr)
{
    heap_caps_free(ptr);
}
/* Hot lookup tables live in internal SRAM: per-pixel random state lookups
 * from PSRAM dominate the turn-around time of every overlay kernel. */
static void *rf_hot_alloc(size_t bytes)
{
    return heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}
static void rf_hot_free(void *ptr)
{
    heap_caps_free(ptr);
}
static inline uint64_t rf_now_us(void)
{
    return (uint64_t)esp_timer_get_time();
}
static inline uint32_t rf_since_us(uint64_t start_us)
{
    const uint64_t now = rf_now_us();
    const uint64_t delta = now >= start_us ? now - start_us : 0;
    return delta > UINT32_MAX ? UINT32_MAX : (uint32_t)delta;
}
static void rf_mem_snap(uint32_t *free_b, uint32_t *largest)
{
    const size_t f = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    const size_t l = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    *free_b = (uint32_t)(f > UINT32_MAX ? UINT32_MAX : f);
    *largest = (uint32_t)(l > UINT32_MAX ? UINT32_MAX : l);
}
#else
typedef struct {
    void *raw;
    size_t size;
} rf_alloc_hdr_t;
static size_t s_rf_alloc_live;
static size_t s_rf_alloc_peak;
static size_t s_rf_alloc_calls;
static size_t s_rf_hot_live;
static void *rf_psram_alloc(size_t bytes)
{
    if (!bytes) bytes = 1;
    rf_alloc_hdr_t *h = (rf_alloc_hdr_t *)malloc(sizeof(*h) + bytes);
    if (!h) return NULL;
    h->raw = h;
    h->size = bytes;
    s_rf_alloc_live += bytes;
    if (s_rf_alloc_live > s_rf_alloc_peak) s_rf_alloc_peak = s_rf_alloc_live;
    s_rf_alloc_calls++;
    return (void *)(h + 1);
}
static void *rf_psram_aligned_alloc(size_t bytes)
{
    if (!bytes) bytes = 1;
    const size_t total = sizeof(rf_alloc_hdr_t) + bytes + RF_PLATE_ALIGN;
    void *raw = malloc(total);
    if (!raw) return NULL;
    uintptr_t base = (uintptr_t)raw + sizeof(rf_alloc_hdr_t);
    uintptr_t aligned = (base + RF_PLATE_ALIGN - 1u) & ~(uintptr_t)(RF_PLATE_ALIGN - 1u);
    rf_alloc_hdr_t *h = (rf_alloc_hdr_t *)(aligned - sizeof(rf_alloc_hdr_t));
    h->raw = raw;
    h->size = bytes;
    s_rf_alloc_live += bytes;
    if (s_rf_alloc_live > s_rf_alloc_peak) s_rf_alloc_peak = s_rf_alloc_live;
    s_rf_alloc_calls++;
    return (void *)aligned;
}
static void rf_psram_free(void *ptr)
{
    if (!ptr) return;
    rf_alloc_hdr_t *h = ((rf_alloc_hdr_t *)ptr) - 1;
    s_rf_alloc_live -= h->size;
    free(h->raw);
}
static void *rf_hot_alloc(size_t bytes)
{
    if (!bytes) bytes = 1;
    void *p = malloc(bytes);
    if (p) s_rf_hot_live += bytes;
    return p;
}
static void rf_hot_free(void *ptr)
{
    free(ptr);
}
static inline uint64_t rf_now_us(void) { return 0; }
static void rf_mem_snap(uint32_t *free_b, uint32_t *largest)
{
    *free_b = 0;
    *largest = 0;
}
static inline uint32_t rf_since_us(uint64_t start_us)
{
    (void)start_us;
    return 0;
}
#endif

#define RF_ATLAS_COUNT 3
#define RF_REST_LEVEL_BASE 92
#define RF_REST_LEVEL_COUNT 24 /* ambient a8 in [92, 115] while hero_a == 1 */
#define RF_PLATE_PIXELS (APP_RENDER_W * APP_RENDER_H)
#define RF_FRAME_MAX 640
#define RF_HASH_BITS 10
#define RF_HASH_SIZE (1u << RF_HASH_BITS)
#define RF_MAX_XMAP 480
#define RF_MAX_ATLAS_DIM 4096
#define RF_REST_EARLY_TICKS 48
#define RF_REST_BACK_HIDDEN 1u
#define RF_REST_BACK_PARTIAL 2u
#define RF_PRIM_CLASS_NONE 0u
#define RF_PRIM_CLASS_HIDDEN 1u
#define RF_PRIM_CLASS_PARTIAL 2u
#define RF_REST_MAX_SHEEN_PENDING 4

enum {
    RF_PLATE_NONE = 0,
    RF_PLATE_REST = 1,
    RF_PLATE_SWAY_READY = 2,
    RF_PLATE_POST_SWAY = 3,
    RF_PLATE_TAP_BASE = 4,
    RF_PLATE_REST_TAP = 5,
};

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t width, height, frame_count, flags;
    uint32_t rgb_bytes, alpha_bytes;
} rf_header_t;

typedef struct __attribute__((packed)) {
    uint32_t id;
    uint16_t x, y, width, height;
    int16_t pivot_x, pivot_y;
} rf_raw_frame_t;

typedef struct {
    raylib_lite_asset_view_t view;
    const uint16_t *rgb;
    const uint8_t *alpha;
    int width, height;
    int frame_count;
    int32_t tex_id;
    bool valid;
} rf_atlas_t;

typedef struct {
    uint16_t x, y, w, h;
    uint8_t atlas;
    uint8_t opaque; /* alpha plane verified all-255 inside this frame */
} rf_frame_t;

typedef struct {
    uint32_t key;
    int16_t frame;
    int16_t pad;
} rf_hash_entry_t;

/* Pixel delta between adjacent rest ambient levels. prev/next allow walking
 * the 24-level chain in either direction without storing 24 full plates. */
typedef struct {
    uint32_t idx;
    uint16_t prev;
    uint16_t next;
} rf_delta_t;

/* Baked early-rest tick override: glint-applied base (mid) and final pixels at
 * that tick's ambient level, sorted by idx. The glinted base feeds the live
 * sheen pass; the final replaces settled output for non-sheen pixels. Runs
 * compress the consecutive screen-index spans. Values are stored compactly:
 * `mid` holds one RGB565 word per entry, `final_bits` marks entries whose
 * final word differs from mid, and `final_diff` packs only those differing
 * final words (~60% of entries have final == mid on the v11 timeline). */
typedef struct {
    uint32_t idx;
    uint16_t count;
    uint16_t off;
} rf_tick_run_t;

typedef struct {
    bool used;
    bool valid;
    int level;
    rf_tick_run_t *runs;
    uint32_t run_count;
    uint16_t *mid;        /* per entry: glint-applied base pixel */
    uint16_t *final_diff; /* packed final words where final != mid */
    uint32_t *final_bits; /* bitset: 1 => final word differs from mid */
    uint32_t final_diff_count;
    uint32_t count;
} rf_rest_tick_t;

/* One petal blend layer for a pixel that a back confetti primitive can touch. */
typedef struct {
    uint16_t src;
    uint8_t raw_a, tr, tg, tb, ta, flags; /* flags bit0: white tint */
} rf_petal_layer_t;

typedef struct {
    uint16_t src;
    uint8_t raw_a, tr, tg, tb, ta, flags;
    uint16_t slot;
    int32_t next;
} rf_layer_tmp_t;

/* Translation-invariant rotated-band raster program. Pixels are stored as
 * compact horizontal spans (canonical coordinates) plus a dense byte of
 * per-state ids; an exact 128-byte blend table per state lives in internal
 * SRAM. Only spans/source mappings are precomputed, never output pixels. */
#define RF_SHEEN_TABLE_COUNT 2

typedef struct {
    int16_t y;      /* canonical destination y */
    int16_t x0;     /* canonical destination x of first pixel */
    uint16_t count; /* number of consecutive pixels */
    uint32_t off;   /* offset into state[] / packed_fb[] */
} rf_sheen_span_t;

#define RF_SHEEN_MAX_STATES 255u
#define RF_SHEEN_STATE_FALLBACK 0xFFu

typedef struct {
    bool valid;
    int source_x, source_y;
    int sw, sh; /* source frame dimensions */
    int atlas_idx;
    float adw, adh;
    float rotation;
    float origin_x, origin_y;
    float canon_dest_x, canon_dest_y;
    int y_base;
    int rows;
    rf_sheen_span_t *spans;
    uint32_t span_count;
    uint16_t max_row_spans;
    uint8_t *state; /* pix_count bytes; RF_SHEEN_STATE_FALLBACK => packed_fb */
    uint32_t *packed_fb; /* only allocated when a fallback state occurs */
    uint32_t pix_count;
    bool frame_opaque;
    /* Per-state exact blend tables (built/cached per layer alpha), internal. */
    uint32_t *states;
    uint16_t state_count;
    uint8_t *blend_table; /* state_count * 128 bytes */
    uint8_t blend_ta;
    bool blend_valid;
} rf_sheen_table_t;

/* Canonical rotated sway-petal sprite: spans + sequential source pixels
 * (RGB565 + raw alpha) with fixed tint. Any integer translation of the
 * canonical fractional destination is applied by shift_x/shift_y, so all 16
 * sway petal/rotation/ghost variants are precompiled once at startup. */
#define RF_PETAL_TABLE_COUNT 16
typedef struct {
    bool valid;
    bool flip_x;
    bool frame_opaque;
    int source_x, source_y;
    int sw, sh;
    int atlas_idx;
    float adw, adh;
    float rotation;
    float origin_x, origin_y;
    float canon_dest_x, canon_dest_y;
    int y_base;
    int rows;
    uint8_t tint_r, tint_g, tint_b;
    rf_sheen_span_t *spans;
    uint32_t span_count;
    uint16_t max_row_spans;
    uint16_t *rgb;
    uint8_t *alpha;
    uint32_t pix_count;
} rf_petal_table_t;

/* Compact steady-rest primitive program. Every pixel touched by a settled
 * confetti primitive is assigned a stable slot in ascending screen order;
 * spans/points reference contiguous slot ranges so the hot pass uses a tiny
 * slot buffer and never needs a screen-sized dense map. */
typedef struct {
    uint16_t slot;
    uint16_t count;
} rf_steady_slot_span_t;
#define RF_STEADY_MIN_T 4.85f
#define RF_STEADY_SPAN_CAP 12288u
#define RF_STEADY_POINT_CAP 2048u
#define RF_STEADY_PIECE_CAP 256u

typedef struct {
    int16_t y, x0, x1;
} rf_steady_span_t;

typedef struct {
    int16_t x, y;
} rf_steady_point_t;

typedef struct {
    uint32_t span_off, point_off;
    uint16_t span_count, point_count;
    uint16_t orig;
    uint8_t kind, has_cross, r, g, b, draws_base;
    uint32_t slot_off;  /* flattened runtime slot list offset */
    uint16_t slot_count;
    uint16_t pad;
    float base_alpha, twinkle, flip_ph, t0, t_land, sort_key;
} rf_steady_piece_t;

typedef struct {
    int table;
    int shift_x, shift_y;
    unsigned ta;
} rf_sheen_pending_t;

/* Round-6 full sway fusion captures canonical petal blits while the scene
 * calls render_draw_sway_petals, then patches those few pixels after the
 * single pose+soft+glints+sheen+vignette scan in exact layer order. */
#define RF_SWAY_MAX_PETAL_PENDING 32
typedef struct {
    int table;
    int shift_x, shift_y;
    unsigned ta;
} rf_petal_pending_t;

/* Compact exact overlay state map + per-state channel output tables.
 * map8 (wide=false) stores uint8 ids: 0 transparent, 1..state_count table
 * states, 255 rare sentinel. map16 (wide=true) stores uint16 ids:
 * 0 transparent, 1..state_count table states, 0xFFFF rare sentinel.
 * Each table state owns a 128-byte table: dst r5 (32) | g6 (64) | b5 (32)
 * yielding the exact expanded-blend output channel directly. Tables and state
 * descriptors live in internal SRAM; only the first RF_STATE_HOT_STATES
 * states get a table, the faint glint tail uses packed arithmetic. Rare
 * pixels read the source atlas frame directly (same 1:1 mapping). */
#define RF_STATE_RARE16 0xFFFFu
#define RF_STATE_RARE8 255u
#define RF_STATE_TABLE_BYTES 128u
/* Round-6e pre-shifted uint16 tables for the soft/vig layers: 128 uint16
 * entries (256 B) per state with R stored as out<<11, G as out<<5, B raw,
 * so a blend is three 16-bit loads plus two ORs (no output shifts). */
#define RF_STATE_TABLE16_BYTES 256u
#define RF_STATE_TABLE16_ENTRIES 128u
#define RF_OVERLAY_MAX_STATES 254u
/* Round-6h budget: scrim's 254-state table+flags move to PSRAM (tap/dark
 * slow phase only), letting the glint table return to the 768-state tier
 * (identity entry 0 + 768 tables = 98,432 B) and soft return to pre-shifted
 * 16-bit tables (table16). Glint rare data stays one dense 4-byte aligned
 * packed array (low16 RGB565, expanded G8, raw alpha) covering every dense
 * width state; runtime gcap can move any (gcap, 768] id to the exact rare
 * path without rebuilding the table. */
#define RF_GLINT_TABLE_STATES 768u
#define RF_STATE_HOT_STATES 512u
#define RF_GLINT_GCAP_MIN 128u
#define RF_PRIM_GLINT_FALLBACK 0xFFFFu
/* Runtime glint table cutoff (set by device bench `swaycfg`; Host default
 * 768 keeps reference/parity behavior). Effective cap is min(gcap, table). */
static uint32_t s_glint_gcap = RF_GLINT_TABLE_STATES;

/* Hot primitive arrays live in internal SRAM when available (PSRAM fallback).
 * Bit index tracks which allocator owns each pointer for exact free/rollback. */
enum {
    RF_PRIM_HOT_PIXELS = 0,
    RF_PRIM_HOT_BUF,
    RF_PRIM_HOT_STATE,
    RF_PRIM_HOT_CLASS,
    RF_PRIM_HOT_SLOTS,
    RF_PRIM_HOT_POINTS,
    RF_PRIM_HOT_GLINT_ID,
    RF_PRIM_HOT_VIG_ID,
    RF_PRIM_HOT_LEVEL_BASE,
};

typedef struct {
    bool valid;
    int w, h;
    bool wide;
    void *map;
    uint16_t state_count;
    uint16_t table_states; /* number of leading states with a blend table */
    uint32_t *states;     /* PSRAM: packed RGBA descriptors 1..state_count */
    uint8_t *table;       /* hot: 128-byte state table base (wide: id0+128) */
    uint16_t *table16;    /* hot: pre-shifted 256-byte state table base */
    uint8_t *table_id0;   /* hot wide: identity entry 0, then state tables */
    bool table_psram;     /* table/table16 live in PSRAM (scrim cold map) */
    bool cold_in_map;     /* table + state_flags share the map allocation */
    uint8_t table_ta;
    bool table_valid;
    uint32_t rare_count;
    uint32_t rare_total; /* unique states beyond the table budget */
    uint32_t *rare_packed_all; /* hot: dense 4B packed entries 1..rare_all */
    uint32_t rare_all;  /* dense rare array entries (wide direct maps) */
    bool rare_hot;
    bool rare_direct; /* rare ids are dense 1-based, no atlas sentinel */
    uint8_t *state_flags; /* hot: id -> active (0 = blend equals dst) */
    bool flags_hot;
    uint32_t *state_pixels; /* PSRAM: pixel count for states 1..state_count */
    uint32_t nonzero_pixels;
    uint32_t count_zero; /* wide map classification counts for the current ta */
    uint32_t count_tab;
    uint32_t count_noop;
    uint32_t count_rare;
    const uint16_t *src_rgb; /* atlas frame base row pointers for rare pixels */
    const uint8_t *src_alpha;
    int src_stride;
} rf_state_map_t;

typedef struct {
    uint32_t key;
    uint32_t count;
} rf_state_hist_t;

struct render_fast {
    rf_atlas_t atlases[RF_ATLAS_COUNT];
    rf_frame_t frames[RF_FRAME_MAX];
    int frame_count;
    rf_hash_entry_t hash[RF_HASH_SIZE];
    int16_t xmap[RF_MAX_XMAP];
    uint16_t *target;
    size_t stride;
    int tw, th;
    bool active;
    bool suppress; /* skip texture blits (rest plate already contains them) */
    bool bake;     /* offscreen bake: skip Engine-only vector primitives */
    bool table_light_pending; /* show plate already contains table_light */
    uint16_t *show_plate;
    /* Rest precomposition: base = bgd+hero+ambient(level)+shadows+petals;
     * final = vignette(242) over glints(31) over base; tapbase = glints(41)
     * over base (rest + tap overlay tail). glints(31) over base is recomputed
     * only for the few sheen/tick pixels that need it, saving one full chain.
     * Only level 0 is stored whole; adjacent levels use pixel deltas. */
    uint16_t *rest_base_cur;
    uint16_t *rest_mid_cur;
    uint16_t *rest_mid41_cur;
    uint16_t *rest_final_cur;
    rf_delta_t *rest_base_deltas[RF_REST_LEVEL_COUNT];
    uint32_t rest_base_delta_count[RF_REST_LEVEL_COUNT];
    rf_delta_t *rest_mid_deltas[RF_REST_LEVEL_COUNT];
    uint32_t rest_mid_delta_count[RF_REST_LEVEL_COUNT];
    rf_delta_t *rest_mid41_deltas[RF_REST_LEVEL_COUNT];
    uint32_t rest_mid41_delta_count[RF_REST_LEVEL_COUNT];
    rf_delta_t *rest_final_deltas[RF_REST_LEVEL_COUNT];
    uint32_t rest_final_delta_count[RF_REST_LEVEL_COUNT];
    int rest_level;
    bool rest_ready;
    /* Pre-sway SWAY_READY chains: bgd+hero480+ambient(level) -> glints(31)
     * (mid) -> vignette(242) (final, steady plate), plus glints(41) (mid41,
     * tap tail). Same 24 ambient levels as rest. */
    uint16_t *sway_mid_cur;
    uint16_t *sway_mid41_cur;
    uint16_t *sway_final_cur;
    rf_delta_t *sway_mid_deltas[RF_REST_LEVEL_COUNT];
    uint32_t sway_mid_delta_count[RF_REST_LEVEL_COUNT];
    rf_delta_t *sway_mid41_deltas[RF_REST_LEVEL_COUNT];
    uint32_t sway_mid41_delta_count[RF_REST_LEVEL_COUNT];
    rf_delta_t *sway_final_deltas[RF_REST_LEVEL_COUNT];
    uint32_t sway_final_delta_count[RF_REST_LEVEL_COUNT];
    int sway_level;
    bool sway_ready;
    /* Post-sway static plates: sway_bg+hero480+soft(242) -> glints(a8) ->
     * vignette(242). Only the levels actually used after the post-sway gate
     * are baked: steady final/mid at glint alpha 26, tap mid at 31/41. */
    uint16_t *post_mid26;
    uint16_t *post_final26;
    uint16_t *post_mid31;
    uint16_t *post_mid41;
    bool post_ready;
    bool post_contiguous; /* post plates are slices of one 4-plate block */
    /* Live plate pass: which prebaked chain produced the copied full plate and
     * the mid (pre-glints-vignette) buffer used to re-compose sheen pixels. */
    int plate_mode;
    const uint16_t *plate_mid_cur;
    uint8_t plate_glint_ta; /* glints alpha (31 or 41) for REST_TAP primitives */
    /* Deferred tap base: mid plate copy, optional REST_TAP primitives and
     * queued sheen layers are composed together with the first scrim pass. */
    bool tap_deferred;
    bool tap_deferred_rest;
    uint8_t tap_deferred_glint_ta;
    uint16_t sway_bg_px;
    /* Live rest overlay: every frame restores the full final plate (device
     * framebuffers rotate in a 3-buffer pool), then compact primitives and
     * sheen spans write touched pixels in exact layer order. */
    bool rest_pass;
    rf_sheen_pending_t rest_sheen_pending[RF_REST_MAX_SHEEN_PENDING];
    int rest_sheen_pending_count;
    rf_sheen_table_t sheen_tables[RF_SHEEN_TABLE_COUNT];
    rf_petal_table_t petal_tables[RF_PETAL_TABLE_COUNT];
    bool petal_tables_ready;
    bool sway_sheen_capture;
    bool sway_capture_failed;
    bool sway_petal_capture;
    bool sway_petal_failed;
    rf_petal_pending_t sway_petal_pending[RF_SWAY_MAX_PETAL_PENDING];
    int sway_petal_pending_count;
    bool rest_steady_ready;
    rf_steady_piece_t *rest_steady_back;
    rf_steady_piece_t *rest_steady_front;
    uint32_t rest_steady_back_count;
    uint32_t rest_steady_front_count;
    rf_steady_slot_span_t *rest_steady_spans;
    uint32_t rest_steady_span_count;
    uint16_t *rest_steady_points; /* runtime slot ids */
    uint32_t rest_steady_point_count;
    uint16_t *rest_steady_slots; /* flattened per-piece span slot list */
    uint32_t rest_steady_slot_count;
    /* Compact steady confetti primitive slots (ascending screen index). */
    uint32_t *rest_prim_pixels;
    uint32_t rest_prim_pixel_count;
    uint16_t *rest_prim_buf;
    uint8_t *rest_prim_state;
    uint8_t *rest_prim_class;
    uint16_t *rest_prim_pre_slot;
    /* Compact per-level base colors for steady primitive slots (replaces the
     * 24-level rest base plate + delta chain at runtime) and compact per-slot
     * glint/vignette state ids for the fill/finish passes. */
    uint16_t *rest_prim_base; /* PSRAM: [level * rest_prim_pixel_count + slot] */
    uint16_t *rest_prim_level_base; /* hot: cached row for rest_level */
    uint16_t *rest_prim_glint_id; /* hot: 0 none, 1..table_states, 0xFFFF fallback */
    uint32_t *rest_prim_glint_packed; /* PSRAM: rare/non-table packed fallback */
    uint8_t *rest_prim_vig_id; /* hot: 0 none, else vig table state id */
    uint32_t rest_prim_hot_mask; /* RF_PRIM_HOT_* ownership bits */
    uint16_t *rest_partial_slots;
    uint32_t rest_partial_slot_count;
    uint32_t rest_back_count; /* bake-only: probed back footprint count */
    const uint32_t *rest_back_idx_bake; /* bake-only probed back pixel list */
    uint16_t *rest_pre_petal; /* [level * rest_back_count + back_slot] at bake;
                               * runtime [level * R + partial_slot] compact */
    uint16_t *rest_partial_plate; /* [level * R] raw plate base for partial slots */
    rf_petal_layer_t *rest_petal_layers;
    uint32_t rest_petal_layer_count;
    uint32_t *rest_partial_off; /* indexed by partial slot r at runtime */
    uint16_t *rest_partial_cnt;
    bool prim_back;
    /* Transient bake hooks. */
    uint8_t *probe_mask;
    bool layer_rec_active;
    const uint16_t *layer_rec_slot;
    rf_layer_tmp_t *layer_records;
    int32_t *layer_head;
    int32_t *layer_tail;
    uint32_t layer_record_count;
    uint32_t layer_record_cap;
    bool layer_rec_overflow;
    bool capture_pre_petal;
    int capture_level;
    /* Early-rest exact tick tables (glinted base + final per 30 Hz tick). */
    rf_rest_tick_t rest_ticks[RF_REST_EARLY_TICKS];
    int rest_tick_count;
    const rf_rest_tick_t *rest_tick_active;
    /* Source geometry of the fixed overlays and compact exact state maps
     * (blend output tables per overlay state) so fullscreen/touched overlays
     * avoid per-pixel multiplies while staying bit-exact. */
    int glint_x, glint_y, glint_w, glint_h;
    int vig_x, vig_y, vig_w, vig_h;
    int soft_x, soft_y, soft_w, soft_h;
    int scrim_x, scrim_y, scrim_w, scrim_h;
    int ambient_x, ambient_y, ambient_w, ambient_h;
    rf_state_map_t glint_map;
    rf_state_map_t vig_map;
    rf_state_map_t soft_map;
    rf_state_map_t scrim_map;
    rf_state_map_t ambient_map; /* bake-only: freed after the sway-ready bake */
    int16_t vig_xmap[APP_RENDER_W];
    int16_t vig_ymap[APP_RENDER_H];
    uint64_t tap_begin_us;
    uint64_t confetti_begin_us;
    render_fast_stats_t stats;
    /* Boot-time diagnostics (periods measured once during render_fast_init). */
    uint32_t init_rest_ms;
    uint32_t init_sway_ms;
    uint32_t init_post_ms;
    uint32_t init_show_ms;
    uint32_t init_sheen_ms;
    uint32_t init_total_ms;
    uint32_t bake_free_before[4];
    uint32_t bake_largest_before[4];
    uint32_t bake_free_after[4];
    uint32_t bake_largest_after[4];
    uint8_t post_alloc_mode;
    uint8_t post_fail_stage;
#if defined(ESP_PLATFORM)
    uint64_t init_start_us;   /* split init: early init start timestamp */
    uint32_t init_early_ms;   /* split init: overlay LUTs + sheen duration */
    ppa_client_handle_t ppa_srm;
    bool ppa_tried;
    bool ppa_ready;
    bool ppa_partial_ok;       /* set only by a passing probe gate */
    uint32_t ppa_partial_rem_mask; /* tested target address remainders (bit rem/4) */
#endif
};

static void *rf_prim_alloc(struct render_fast *fast, unsigned bit, size_t bytes, bool hot)
{
    if (hot) {
        void *p = rf_hot_alloc(bytes);
        if (p) {
            fast->rest_prim_hot_mask |= (1u << bit);
            return p;
        }
    }
    fast->rest_prim_hot_mask &= ~(1u << bit);
    return rf_psram_alloc(bytes);
}


/* Large, sequentially streamed rest primitive arrays live in PSRAM so
 * internal SRAM stays available for per-pixel random lookup tables. */
static void *rf_prim_cold_alloc(struct render_fast *fast, unsigned bit, size_t bytes)
{
    return rf_prim_alloc(fast, bit, bytes, false);
}

static void rf_prim_hot_free(struct render_fast *fast, unsigned bit, void *ptr)
{
    if (!ptr) return;
    if (fast->rest_prim_hot_mask & (1u << bit)) rf_hot_free(ptr);
    else rf_psram_free(ptr);
    fast->rest_prim_hot_mask &= ~(1u << bit);
}

static inline uint16_t rf_rgb565(Color c)
{
    return (uint16_t)(((uint16_t)(c.r & 0xf8U) << 8) |
                      ((uint16_t)(c.g & 0xfcU) << 3) | (uint16_t)(c.b >> 3));
}

static inline uint32_t rf_hash_slot(uint32_t key)
{
    return (key * 2654435761u) >> (32 - RF_HASH_BITS);
}

static uint32_t rf_key(uint32_t tex_id, int x, int y)
{
    return ((uint32_t)(tex_id & 15U) << 24) | ((uint32_t)(x & 0xfff) << 12) |
           (uint32_t)(y & 0xfff);
}

static void rf_hash_clear(struct render_fast *fast)
{
    for (unsigned i = 0; i < RF_HASH_SIZE; ++i) {
        fast->hash[i].key = 0;
        fast->hash[i].frame = -1;
    }
}

static bool rf_hash_insert(struct render_fast *fast, uint32_t key, int frame_idx)
{
    uint32_t slot = rf_hash_slot(key);
    for (unsigned probe = 0; probe < RF_HASH_SIZE; ++probe) {
        rf_hash_entry_t *e = &fast->hash[(slot + probe) & (RF_HASH_SIZE - 1)];
        if (e->key == 0) {
            e->key = key;
            e->frame = (int16_t)frame_idx;
            return true;
        }
        if (e->key == key) {
            return true; /* first registration wins; origins are unique per atlas */
        }
    }
    return false;
}

static const rf_frame_t *rf_lookup(struct render_fast *fast, uint32_t tex_id, int x, int y)
{
    if (!x && !y) {
        /* fall through: key still carries tex_id */
    }
    uint32_t key = rf_key(tex_id, x, y);
    uint32_t slot = rf_hash_slot(key);
    for (unsigned probe = 0; probe < RF_HASH_SIZE; ++probe) {
        const rf_hash_entry_t *e = &fast->hash[(slot + probe) & (RF_HASH_SIZE - 1)];
        if (e->key == key) {
            if (e->frame < 0) return NULL;
            return &fast->frames[e->frame];
        }
        if (e->key == 0) return NULL;
    }
    return NULL;
}

/* ---------------- exact blend kernels (mirror Engine renderer) ---------------- */

/* Exact unsigned x / 65025 for x <= 255 * 65025 (16,581,375), verified over
 * the full range: M = ceil(2^40 / 65025), worst error term x*(M*d-2^40) < 2^40.
 * One 64-bit multiply replaces the slow iterative integer divide. */
static inline __attribute__((always_inline)) uint32_t rf_div65025(uint32_t x)
{
    return (uint32_t)(((uint64_t)x * 16909061ULL) >> 40);
}

static inline uint16_t rf_tint565(uint16_t p, unsigned tr, unsigned tg, unsigned tb)
{
    if (tr == 255U && tg == 255U && tb == 255U) return p;
    return (uint16_t)((((p >> 11) & 31U) * tr / 255U) << 11 |
                      (((p >> 5) & 63U) * tg / 255U) << 5 | (p & 31U) * tb / 255U);
}

/* Exact floor(x / 65025) for x <= 510 * 65025 (33,162,750), used by the
 * rare RGB565 blend below. floor(t / 65025) for signed t in [-255*65025,
 * +255*65025] is computed by biasing t with 255*65025 before this divide. */
static inline __attribute__((always_inline)) uint32_t rf_div65025_biased(uint32_t x)
{
    return (uint32_t)(((uint64_t)x * 33818121ULL) >> 41);
}

/* White blend from raw RGB565 + raw alpha, algebraically identical to
 * rf_overlay_blend_white()/rf_blend_white_a(): with inv = 65025 - a,
 *   floor((sr*a + dr*inv)/65025) = dr + floor((sr-dr)*a/65025).
 * This removes the per-channel destination*inverse multiply and avoids
 * unpacking expanded 8-bit channels for every rare pixel. */
static inline __attribute__((always_inline)) unsigned rf_blend_white_rgb565_a(
    unsigned dst, uint16_t src, unsigned raw_a, unsigned ta)
{
    const unsigned a = raw_a * ta;
    const unsigned sr = src >> 11, sg = (src >> 5) & 63U, sb = src & 31U;
    const unsigned sr8 = (sr << 3) | (sr >> 2);
    const unsigned sg8 = (sg << 2) | (sg >> 4);
    const unsigned sb8 = (sb << 3) | (sb >> 2);
    const unsigned dr = dst >> 11, dg = (dst >> 5) & 63U, db = dst & 31U;
    const unsigned dr8 = (dr << 3) | (dr >> 2);
    const unsigned dg8 = (dg << 2) | (dg >> 4);
    const unsigned db8 = (db << 3) | (db >> 2);
    const int32_t bias = 255 * 65025;
    const int32_t tr = (int32_t)(sr8 - dr8) * (int32_t)a;
    const int32_t tg = (int32_t)(sg8 - dg8) * (int32_t)a;
    const int32_t tb = (int32_t)(sb8 - db8) * (int32_t)a;
    const uint32_t qr = rf_div65025_biased((uint32_t)(tr + bias));
    const uint32_t qg = rf_div65025_biased((uint32_t)(tg + bias));
    const uint32_t qb = rf_div65025_biased((uint32_t)(tb + bias));
    const unsigned r8 = dr8 + qr - 255U;
    const unsigned g8 = dg8 + qg - 255U;
    const unsigned b8 = db8 + qb - 255U;
    return ((r8 >> 3) << 11) | ((g8 >> 2) << 5) | (b8 >> 3);
}

/* Exact 5/6-bit channel quotients for the direct RGB565 blend below:
 * floor(sum / (65025*8)) and floor(sum / (65025*4)) for every possible
 * sum in [0, 255*65025]. One shared 32-bit multiplier with >>13/>>12
 * post-shift; exhaustive over the full input range. */
#define RF_DIV_WHITE_M 67636241ULL
static inline __attribute__((always_inline)) uint32_t rf_div_white_rb(uint32_t x)
{
    return (uint32_t)(((uint64_t)x * RF_DIV_WHITE_M) >> 45);
}

static inline __attribute__((always_inline)) uint32_t rf_div_white_g(uint32_t x)
{
    return (uint32_t)(((uint64_t)x * RF_DIV_WHITE_M) >> 44);
}

/* Single-load rare-state white blend. Packed layout (built once per map):
 *   bits  0..15: source RGB565
 *   bits 16..23: pre-expanded source G8 (key's expanded green)
 *   bits 24..31: raw alpha
 * The direct quotient folds the final RGB565 shift into the divisor, so each
 * channel is one sr*a multiply, one dr*inv multiply and one mulhu (no bias
 * add/sub and no post-quotient 8-bit round trip). Bit-identical to
 * rf_blend_white_rgb565_a()/rf_overlay_blend_white(). */
static inline __attribute__((always_inline)) unsigned rf_blend_white_packed_a(
    unsigned dst, uint32_t packed, unsigned ta)
{
    const unsigned a = (packed >> 24) * ta;
    const unsigned inv = 65025U - a;
    const unsigned sg = (packed >> 16) & 0xffU;
    const unsigned rgb = packed & 0xffffU;
    const unsigned sr5 = rgb >> 11, sb5 = rgb & 31U;
    const unsigned sr = (sr5 << 3) | (sr5 >> 2);
    const unsigned sb = (sb5 << 3) | (sb5 >> 2);
    const unsigned dr5 = dst >> 11, dg6 = (dst >> 5) & 63U, db5 = dst & 31U;
    const unsigned dr = (dr5 << 3) | (dr5 >> 2);
    const unsigned dg = (dg6 << 2) | (dg6 >> 4);
    const unsigned db = (db5 << 3) | (db5 >> 2);
    const unsigned r = rf_div_white_rb(sr * a + dr * inv);
    const unsigned g = rf_div_white_g(sg * a + dg * inv);
    const unsigned b = rf_div_white_rb(sb * a + db * inv);
    return (r << 11) | (g << 5) | b;
}

/* Exact Engine texture_blend() for arbitrary tint/raw alpha. */
static inline uint16_t rf_texture_blend(uint16_t dst, uint16_t src, unsigned raw_a,
                                        unsigned tr, unsigned tg, unsigned tb,
                                        unsigned ta, bool white)
{
    if (white) {
        /* tint.rgb = 255 cancels a factor 255 (same quotient as Engine). */
        return (uint16_t)rf_blend_white_rgb565_a(dst, src, raw_a, ta);
    }
    unsigned a = raw_a * ta;
    unsigned inverse = 65025U - a;
    unsigned sr = src >> 11, sg = (src >> 5) & 63U, sb = src & 31U;
    unsigned dr = dst >> 11, dg = (dst >> 5) & 63U, db = dst & 31U;
    sr = (sr << 3) | (sr >> 2);
    sg = (sg << 2) | (sg >> 4);
    sb = (sb << 3) | (sb >> 2);
    dr = (dr << 3) | (dr >> 2);
    dg = (dg << 2) | (dg >> 4);
    db = (db << 3) | (db >> 2);
    unsigned r = (sr * tr * a + dr * 255U * inverse) / 16581375U;
    unsigned g = (sg * tg * a + dg * 255U * inverse) / 16581375U;
    unsigned b = (sb * tb * a + db * 255U * inverse) / 16581375U;
    return (uint16_t)((r >> 3) << 11 | (g >> 2) << 5 | (b >> 3));
}

/* ---------------- rest overlay state (exact layer order) ----------------
 * REST frames are: base plate (hero+ambient+baked burst textures), then live
 * vector primitives, glints(alpha 31), sheen bands, vignette(alpha 242).
 * The final plate copy already holds vignette(glints(base)); touched pixels
 * are recomputed from base in exact Engine order through the state machine. */

static inline uint32_t rf_pack_overlay(uint16_t src, unsigned raw_a)
{
    unsigned sr = src >> 11, sg = (src >> 5) & 63U, sb = src & 31U;
    sr = (sr << 3) | (sr >> 2);
    sg = (sg << 2) | (sg >> 4);
    sb = (sb << 3) | (sb >> 2);
    return sr | (sg << 8) | (sb << 16) | ((raw_a & 0xffU) << 24);
}

/* Recover the original RGB565 word from rf_pack_overlay(): the expanded
 * channels have the source bits in their top 5/6/5 positions. */
static inline uint16_t rf_rgb565_from_packed(uint32_t packed)
{
    const unsigned sr = packed & 0xffU;
    const unsigned sg = (packed >> 8) & 0xffU;
    const unsigned sb = (packed >> 16) & 0xffU;
    return (uint16_t)(((sr >> 3) << 11) | (((sg >> 2) & 63U) << 5) |
                      (sb >> 3));
}

/* Same arithmetic as rf_texture_blend(..., white=true) with pre-expanded
 * source channels and raw alpha packed in a screen-space table entry. */
static inline uint16_t rf_overlay_blend_white(uint16_t dst, uint32_t packed, unsigned ta)
{
    const unsigned raw_a = packed >> 24;
    if (!raw_a) return dst;
    const unsigned a = raw_a * ta;
    const unsigned inverse = 65025U - a;
    const unsigned sr = packed & 0xffU, sg = (packed >> 8) & 0xffU,
                   sb = (packed >> 16) & 0xffU;
    unsigned dr = dst >> 11, dg = (dst >> 5) & 63U, db = dst & 31U;
    dr = (dr << 3) | (dr >> 2);
    dg = (dg << 2) | (dg >> 4);
    db = (db << 3) | (db >> 2);
    const unsigned r = rf_div65025(sr * a + dr * inverse);
    const unsigned g = rf_div65025(sg * a + dg * inverse);
    const unsigned b = rf_div65025(sb * a + db * inverse);
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

/* Packed-white blend specialized for a known alpha source table entry when
 * the overlay state already pre-multiplies raw alpha by the layer alpha.
 * Identical arithmetic to rf_texture_blend(..., white=true). */
static inline __attribute__((always_inline)) unsigned rf_blend_white_a(unsigned dst, uint32_t packed, unsigned a)
{
    const unsigned inverse = 65025U - a;
    const unsigned sr = packed & 0xffU, sg = (packed >> 8) & 0xffU,
                   sb = (packed >> 16) & 0xffU;
    unsigned dr = dst >> 11, dg = (dst >> 5) & 63U, db = dst & 31U;
    dr = (dr << 3) | (dr >> 2);
    dg = (dg << 2) | (dg >> 4);
    db = (db << 3) | (db >> 2);
    const unsigned r = rf_div65025(sr * a + dr * inverse);
    const unsigned g = rf_div65025(sg * a + dg * inverse);
    const unsigned b = rf_div65025(sb * a + db * inverse);
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

/* Exact direct quotients used while filling per-state channel tables:
 * floor(x / 520200) == ((uint64_t)x * 16909061) >> 43 (5-bit RGB565 channel)
 * floor(x / 260100) == ((uint64_t)x * 16909061) >> 42 (6-bit green channel)
 * for all x <= 255 * 65025, verified exhaustively. */
static void rf_fill_state_blend(uint8_t *tab, uint32_t packed, unsigned ta)
{
    const unsigned raw_a = packed >> 24;
    const unsigned a = raw_a * ta;
    const unsigned inverse = 65025U - a;
    const unsigned sr = packed & 0xffU, sg = (packed >> 8) & 0xffU,
                   sb = (packed >> 16) & 0xffU;
    const unsigned sa = sr * a, sb_a = sb * a, sg_a = sg * a;
    for (unsigned d = 0; d < 32U; ++d) {
        const unsigned d8 = (d << 3) | (d >> 2);
        const uint32_t v = sa + d8 * inverse;
        tab[d] = (uint8_t)(((uint64_t)v * 16909061ULL) >> 43);
    }
    for (unsigned d = 0; d < 64U; ++d) {
        const unsigned d8 = (d << 2) | (d >> 4);
        const uint32_t v = sg_a + d8 * inverse;
        tab[32U + d] = (uint8_t)(((uint64_t)v * 16909061ULL) >> 42);
    }
    for (unsigned d = 0; d < 32U; ++d) {
        const unsigned d8 = (d << 3) | (d >> 2);
        const uint32_t v = sb_a + d8 * inverse;
        tab[96U + d] = (uint8_t)(((uint64_t)v * 16909061ULL) >> 43);
    }
}

static inline __attribute__((always_inline)) unsigned rf_state_blend_px(unsigned dst, const uint8_t *tab)
{
    return ((unsigned)tab[dst >> 11] << 11) |
           ((unsigned)tab[32U + ((dst >> 5) & 63U)] << 5) |
           (unsigned)tab[96U + (dst & 31U)];
}

static void rf_fill_state_blend16(uint16_t *tab, uint32_t packed, unsigned ta)
{
    const unsigned raw_a = packed >> 24;
    const unsigned a = raw_a * ta;
    const unsigned inverse = 65025U - a;
    const unsigned sr = packed & 0xffU, sg = (packed >> 8) & 0xffU,
                   sb = (packed >> 16) & 0xffU;
    const unsigned sa = sr * a, sb_a = sb * a, sg_a = sg * a;
    for (unsigned d = 0; d < 32U; ++d) {
        const unsigned d8 = (d << 3) | (d >> 2);
        const uint32_t v = sa + d8 * inverse;
        tab[d] = (uint16_t)((((uint64_t)v * 16909061ULL) >> 43) << 11);
    }
    for (unsigned d = 0; d < 64U; ++d) {
        const unsigned d8 = (d << 2) | (d >> 4);
        const uint32_t v = sg_a + d8 * inverse;
        tab[32U + d] = (uint16_t)((((uint64_t)v * 16909061ULL) >> 42) << 5);
    }
    for (unsigned d = 0; d < 32U; ++d) {
        const unsigned d8 = (d << 3) | (d >> 2);
        const uint32_t v = sb_a + d8 * inverse;
        tab[96U + d] = (uint16_t)(((uint64_t)v * 16909061ULL) >> 43);
    }
}

static inline __attribute__((always_inline)) unsigned rf_state_blend_px16(unsigned dst, const uint16_t *tab)
{
    return (unsigned)tab[dst >> 11] |
           (unsigned)tab[32U + ((dst >> 5) & 63U)] |
           (unsigned)tab[96U + (dst & 31U)];
}

/* Blend two adjacent horizontally paired pixels sharing one state table with
 * a single 32-bit load/store (caller guarantees 4-byte alignment). */
static inline void rf_state_blend_pair32(uint16_t *p, const uint8_t *tab)
{
    uint32_t d;
    memcpy(&d, p, sizeof(d));
    const uint16_t o0 = rf_state_blend_px((uint16_t)d, tab);
    const uint16_t o1 = rf_state_blend_px((uint16_t)(d >> 16), tab);
    const uint32_t o = (uint32_t)o0 | ((uint32_t)o1 << 16);
    memcpy(p, &o, sizeof(o));
}

static inline void rf_state_blend_pair32_16(uint16_t *p, const uint16_t *tab)
{
    uint32_t d;
    memcpy(&d, p, sizeof(d));
    const uint16_t o0 = rf_state_blend_px16((uint16_t)d, tab);
    const uint16_t o1 = rf_state_blend_px16((uint16_t)(d >> 16), tab);
    const uint32_t o = (uint32_t)o0 | ((uint32_t)o1 << 16);
    memcpy(p, &o, sizeof(o));
}

static inline void rf_state_blend_pair_packed32(uint16_t *p, uint32_t packed, unsigned ta)
{
    uint32_t d;
    memcpy(&d, p, sizeof(d));
    const uint16_t o0 = rf_overlay_blend_white((uint16_t)d, packed, ta);
    const uint16_t o1 = rf_overlay_blend_white((uint16_t)(d >> 16), packed, ta);
    const uint32_t o = (uint32_t)o0 | ((uint32_t)o1 << 16);
    memcpy(p, &o, sizeof(o));
}

static inline uint32_t rf_state_table_cap(const rf_state_map_t *m)
{
    uint32_t cap = m->table_states;
    if (m->wide && m->rare_direct && m->rare_packed_all) {
        uint32_t gc = s_glint_gcap;
        if (gc > RF_GLINT_TABLE_STATES) gc = RF_GLINT_TABLE_STATES;
        if (gc < cap) cap = gc;
    }
    return cap;
}

static bool rf_state_prepare(rf_state_map_t *m, unsigned ta)
{
    if (!m || !m->valid || !m->states || (!m->table && !m->table16) ||
        !m->state_count) {
        return false;
    }
    if (!(m->table_valid && m->table_ta == (uint8_t)ta)) {
        if (m->table16) {
            for (uint32_t s = 0; s < m->table_states; ++s) {
                rf_fill_state_blend16(
                    m->table16 + (size_t)s * RF_STATE_TABLE16_ENTRIES,
                    m->states[s], ta);
            }
        } else {
            for (uint32_t s = 0; s < m->table_states; ++s) {
                rf_fill_state_blend(m->table + (size_t)s * RF_STATE_TABLE_BYTES,
                                    m->states[s], ta);
            }
        }
        if (m->state_flags) {
            m->state_flags[0] = 0;
            for (uint32_t s = 0; s < m->state_count; ++s) {
                if (s >= m->table_states) {
                    m->state_flags[s + 1u] = 1u;
                    continue;
                }
                /* Exact identity test on the filled channel table: skip only
                 * states whose blend output equals dst for every channel value. */
                bool identity = true;
                if (m->table16) {
                    const uint16_t *tab =
                        m->table16 + (size_t)s * RF_STATE_TABLE16_ENTRIES;
                    for (unsigned d = 0; d < 32U; ++d) {
                        if (tab[d] != (uint16_t)(d << 11) ||
                            tab[96U + d] != (uint16_t)d) {
                            identity = false;
                            break;
                        }
                    }
                    if (identity) {
                        for (unsigned d = 0; d < 64U; ++d) {
                            if (tab[32U + d] != (uint16_t)(d << 5)) {
                                identity = false;
                                break;
                            }
                        }
                    }
                } else {
                    const uint8_t *tab =
                        m->table + (size_t)s * RF_STATE_TABLE_BYTES;
                    for (unsigned d = 0; d < 32U; ++d) {
                        if (tab[d] != d || tab[96U + d] != d) {
                            identity = false;
                            break;
                        }
                    }
                    if (identity) {
                        for (unsigned d = 0; d < 64U; ++d) {
                            if (tab[32U + d] != d) {
                                identity = false;
                                break;
                            }
                        }
                    }
                }
                m->state_flags[s + 1u] = identity ? 0u : 1u;
            }
        }
        m->table_ta = (uint8_t)ta;
        m->table_valid = true;
    }
    /* Wide classification counts depend on runtime gcap, so refresh them on
     * every prepare (table contents themselves stay built once per ta). */
    if (m->wide && m->state_pixels && m->state_flags) {
        uint32_t tab = 0, noop = 0;
        const uint32_t ts = rf_state_table_cap(m);
        const uint32_t limit = ts < m->state_count ? ts : m->state_count;
        for (uint32_t s = 0; s < limit; ++s) {
            if (m->state_flags[s + 1u]) tab += m->state_pixels[s];
            else noop += m->state_pixels[s];
        }
        m->count_tab = tab;
        m->count_noop = noop;
        m->count_rare = m->nonzero_pixels > tab + noop
                            ? m->nonzero_pixels - tab - noop : 0u;
        const uint32_t total = (uint32_t)m->w * (uint32_t)m->h;
        m->count_zero = total > m->nonzero_pixels
                            ? total - m->nonzero_pixels : 0u;
    }
    return true;
}

/* Rare (non-table) state lookup: the map is a 1:1 copy of the overlay frame,
 * so the packed color+alpha is read straight from the source atlas. */
static inline uint32_t rf_state_rare_packed_xy(const rf_state_map_t *m, int mx, int my)
{
    if (!m->src_rgb) return 0;
    const size_t off = (size_t)my * (size_t)m->src_stride + (size_t)mx;
    const unsigned raw_a = m->src_alpha ? m->src_alpha[off] : 255U;
    if (!raw_a) return 0;
    return rf_pack_overlay(m->src_rgb[off], raw_a);
}

static inline uint16_t rf_state_blend_id(const rf_state_map_t *m, uint32_t id, uint16_t dst,
                                         unsigned ta)
{
    const uint32_t cap = rf_state_table_cap(m);
    if (id <= cap) {
        if (m->table16) {
            return (uint16_t)rf_state_blend_px16(
                dst, m->table16 + (size_t)(id - 1U) * RF_STATE_TABLE16_ENTRIES);
        }
        return rf_state_blend_px(dst, m->table + (size_t)(id - 1U) * RF_STATE_TABLE_BYTES);
    }
    if (m->wide && m->rare_direct && m->rare_packed_all &&
        id <= m->rare_all) {
        return (uint16_t)rf_blend_white_packed_a(
            dst, m->rare_packed_all[id - 1U], ta);
    }
    if (id <= m->state_count && m->states) {
        return rf_overlay_blend_white(dst, m->states[id - 1U], ta);
    }
    return dst;
}

/* Exact rare-array blend for wide dense maps (id is dense 1..rare_all). */
static inline bool rf_state_dense_rare_px(const rf_state_map_t *m, uint32_t id,
                                          uint16_t *dst, unsigned ta)
{
    if (!m->rare_direct || !m->rare_packed_all || !id ||
        id > m->rare_all) {
        return false;
    }
    *dst = (uint16_t)rf_blend_white_packed_a(
        *dst, m->rare_packed_all[id - 1U], ta);
    return true;
}

static void rf_state_rare_free(uint32_t *packed, bool hot)
{
    if (!packed) return;
    if (hot) rf_hot_free(packed);
    else rf_psram_free(packed);
}

static void rf_state_map_free(rf_state_map_t *m)
{
    if (!m) return;
    if (m->map) rf_psram_free(m->map);
    if (m->states) rf_psram_free(m->states);
    if (!m->cold_in_map) {
        if (m->table_id0) {
            rf_hot_free(m->table_id0);
        } else if (m->table) {
            if (m->table_psram) rf_psram_free(m->table);
            else rf_hot_free(m->table);
        }
        if (m->table16) {
            if (m->table_psram) rf_psram_free(m->table16);
            else rf_hot_free(m->table16);
        }
    }
    rf_state_rare_free(m->rare_packed_all, m->rare_hot);
    if (m->state_flags && !m->cold_in_map) {
        if (m->flags_hot) rf_hot_free(m->state_flags);
        else rf_psram_free(m->state_flags);
    }
    if (m->state_pixels) rf_psram_free(m->state_pixels);
    memset(m, 0, sizeof(*m));
}

/* Resolve a packed RGBA state for ids beyond the hot table: wide dense maps
 * reconstruct from the packed rare_packed_all array (dense id 1-based);
 * legacy sentinel rare ids fall back to the atlas. */
static inline uint32_t rf_state_packed_id(const rf_state_map_t *m, uint32_t id)
{
    if (!m || !id) return 0u;
    if (id <= m->state_count && m->states) return m->states[id - 1u];
    if (m->rare_direct && m->rare_packed_all && id <= m->rare_all) {
        const uint32_t p = m->rare_packed_all[id - 1u];
        return rf_pack_overlay((uint16_t)(p & 0xffffu), p >> 24);
    }
    return 0u;
}

/* Exact per-pixel overlay map application. Used for touched/primitive pixels
 * and for small helper paths where scanning the whole map is wasteful. */
static inline uint16_t rf_state_apply_px(rf_state_map_t *m, int x, int y, uint16_t dst,
                                         unsigned ta)
{
    if (!m || !m->valid || !m->map) return dst;
    if ((unsigned)x >= (unsigned)m->w || (unsigned)y >= (unsigned)m->h) return dst;
    const uint32_t mi = (uint32_t)y * (uint32_t)m->w + (uint32_t)x;
    uint32_t id;
    if (m->wide) id = ((const uint16_t *)m->map)[mi];
    else id = ((const uint8_t *)m->map)[mi];
    if (!id) return dst;
    if ((m->wide && id == RF_STATE_RARE16) || (!m->wide && id == RF_STATE_RARE8)) {
        const uint32_t packed = rf_state_rare_packed_xy(m, x, y);
        if (!packed) return dst;
        return rf_overlay_blend_white(dst, packed, ta);
    }
    if (!rf_state_prepare(m, ta)) return dst;
    return rf_state_blend_id(m, id, dst, ta);
}

/* Vignette state id for one screen pixel (240x240 half-resolution map). */
static inline uint8_t rf_vig_id_at(const struct render_fast *fast, int x, int y)
{
    const int vx = fast->vig_xmap[x];
    const int vy = fast->vig_ymap[y];
    if ((unsigned)vx >= (unsigned)fast->vig_map.w ||
        (unsigned)vy >= (unsigned)fast->vig_map.h) return 0;
    return ((const uint8_t *)fast->vig_map.map)[(uint32_t)vy * (uint32_t)fast->vig_map.w +
                                                (uint32_t)vx];
}

static inline uint16_t rf_rest_apply_glints_ta(struct render_fast *fast, int x, int y,
                                               uint16_t dst, unsigned ta)
{
    if (!fast || !fast->glint_map.valid) return dst;
    return rf_state_apply_px(&fast->glint_map, x, y, dst, ta);
}

static inline uint16_t rf_rest_apply_vignette(struct render_fast *fast, int x, int y,
                                              uint16_t dst)
{
    if (!fast || !fast->vig_map.valid || !fast->vig_w || !fast->vig_h) return dst;
    const int vx = fast->vig_xmap[x];
    const int vy = fast->vig_ymap[y];
    if ((unsigned)vx >= (unsigned)fast->vig_w || (unsigned)vy >= (unsigned)fast->vig_h) {
        return dst;
    }
    return rf_state_apply_px(&fast->vig_map, vx, vy, dst, 242U);
}

static inline uint16_t rf_rest_apply_glints_idx_ta(struct render_fast *fast,
                                                   uint32_t idx, uint16_t dst, unsigned ta)
{
    if (!fast || !fast->glint_map.valid) return dst;
    const int y = (int)(idx / (uint32_t)APP_RENDER_W);
    const int x = (int)(idx - (uint32_t)y * (uint32_t)APP_RENDER_W);
    return rf_rest_apply_glints_ta(fast, x, y, dst, ta);
}

static inline uint16_t rf_rest_apply_glints_idx(struct render_fast *fast, uint32_t idx,
                                                uint16_t dst)
{
    return rf_rest_apply_glints_idx_ta(fast, idx, dst, 31U);
}


/* Fullscreen state-map pass (soft/scrim/vignette at 240->480 half sampling or
 * the 480x480 glints map). Returns the number of blended pixels.
 * Optimized paths:
 *  - half-resolution 240x240 maps process 2 horizontal pixels per map byte
 *    via a single 32-bit destination load/store;
 *  - full-screen wide maps check the table threshold once per pixel and read
 *    rare tails from the source atlas. */
static uint32_t rf_state_scan_fullscreen(rf_state_map_t *m, uint16_t *target, size_t stride,
                                         int x0, int y0, int x1, int y1, bool half,
                                         const int16_t *xmap, const int16_t *ymap,
                                         unsigned ta)
{
    if (!m || !m->valid || !m->map || (!m->table && !m->table16) ||
        !m->state_count) {
        return 0;
    }
    if (!rf_state_prepare(m, ta)) return 0;
    const uint8_t *table = m->table;
    const uint16_t *table16 = m->table16;
    const int mw = m->w, mh = m->h;
    const bool wide = m->wide;
    const int table_states = (int)rf_state_table_cap(m);
    uint32_t blended = 0;
    if (!wide && half && !xmap && !ymap && x0 == 0 && y0 == 0 &&
        x1 == APP_RENDER_W && y1 == APP_RENDER_H && stride == (size_t)APP_RENDER_W &&
        mw == APP_RENDER_W / 2 && mh == APP_RENDER_H / 2 &&
        ((uintptr_t)target & 3u) == 0u) {
        /* Full-screen 240x240 half map: each map cell drives a 2x2 block of
         * screen pixels via two 32-bit destination load/stores, amortizing map
         * reads and table pointer arithmetic across four pixels. */
        const uint8_t *m8 = (const uint8_t *)m->map;
        const uint8_t *flags = m->state_flags;
        const uint32_t rare_id = RF_STATE_RARE8;
        for (int my = 0; my < mh; ++my) {
            const uint8_t *mrow = m8 + (size_t)my * (size_t)mw;
            uint16_t *r0 = target + (size_t)(2 * my) * stride;
            uint16_t *r1 = r0 + stride;
            for (int mx = 0; mx < mw; ++mx) {
                const uint32_t id = mrow[mx];
                if (!id) continue;
                if ((int)id <= table_states && flags && !flags[id]) continue;
                uint16_t *p0 = r0 + 2 * mx;
                uint16_t *p1 = r1 + 2 * mx;
                if (id != rare_id && (int)id <= table_states) {
                    if (table16) {
                        const uint16_t *tab =
                            table16 + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES;
                        rf_state_blend_pair32_16(p0, tab);
                        rf_state_blend_pair32_16(p1, tab);
                    } else {
                        const uint8_t *tab =
                            table + (size_t)(id - 1u) * RF_STATE_TABLE_BYTES;
                        rf_state_blend_pair32(p0, tab);
                        rf_state_blend_pair32(p1, tab);
                    }
                } else if (id == rare_id) {
                    const uint32_t packed = rf_state_rare_packed_xy(m, mx, my);
                    if (!packed) continue;
                    rf_state_blend_pair_packed32(p0, packed, ta);
                    rf_state_blend_pair_packed32(p1, packed, ta);
                } else {
                    const uint32_t packed = m->states[id - 1u];
                    rf_state_blend_pair_packed32(p0, packed, ta);
                    rf_state_blend_pair_packed32(p1, packed, ta);
                }
                blended += 4;
            }
        }
        return blended;
    }
    if (!wide && half && !xmap && !ymap && mw * 2 >= x1 && mh * 2 >= y1 && x0 >= 0 &&
        y0 >= 0) {
        /* Direct 240x240 half map: x/2, y/2, two pixels share one map byte. */
        const uint8_t *m8 = (const uint8_t *)m->map;
        const uint32_t rare_id = RF_STATE_RARE8;
        for (int y = y0; y < y1; ++y) {
            const int my = y >> 1;
            if ((unsigned)my >= (unsigned)mh) continue;
            const uint8_t *mrow = m8 + (size_t)my * (size_t)mw;
            uint16_t *dst = target + (size_t)y * stride;
            int x = x0;
            /* Head until 2-pixel aligned. */
            if (x & 1) {
                const uint32_t id = mrow[x >> 1];
                if (id) {
                    const uint16_t d = dst[x];
                    if (id == rare_id) {
                        const uint32_t packed = rf_state_rare_packed_xy(m, x >> 1, my);
                        if (packed) {
                            dst[x] = rf_overlay_blend_white(d, packed, ta);
                            ++blended;
                        }
                    } else {
                        dst[x] = rf_state_blend_id(m, id, d, ta);
                        ++blended;
                    }
                }
                ++x;
            }
            for (; x + 1 < x1; x += 2) {
                const uint32_t id = mrow[x >> 1];
                if (!id) continue;
                uint16_t *p = dst + x;
                if ((uintptr_t)p & 3u || id == rare_id) {
                    for (int k = 0; k < 2; ++k) {
                        const uint16_t d = p[k];
                        if (id == rare_id) {
                            const uint32_t packed =
                                rf_state_rare_packed_xy(m, x >> 1, my);
                            if (packed) {
                                p[k] = rf_overlay_blend_white(d, packed, ta);
                                ++blended;
                            }
                        } else {
                            p[k] = rf_state_blend_id(m, id, d, ta);
                            ++blended;
                        }
                    }
                    continue;
                }
                uint32_t d2;
                memcpy(&d2, p, sizeof(d2));
                const uint16_t o0 = rf_state_blend_id(m, id, (uint16_t)d2, ta);
                const uint16_t o1 = rf_state_blend_id(m, id, (uint16_t)(d2 >> 16), ta);
                const uint32_t o2 = (uint32_t)o0 | ((uint32_t)o1 << 16);
                memcpy(p, &o2, sizeof(o2));
                blended += 2;
            }
            if (x < x1) {
                const uint32_t id = mrow[x >> 1];
                if (id) {
                    const uint16_t d = dst[x];
                    if (id == rare_id) {
                        const uint32_t packed = rf_state_rare_packed_xy(m, x >> 1, my);
                        if (packed) {
                            dst[x] = rf_overlay_blend_white(d, packed, ta);
                            ++blended;
                        }
                    } else {
                        dst[x] = rf_state_blend_id(m, id, d, ta);
                        ++blended;
                    }
                }
            }
        }
        return blended;
    }
    if (wide && !half && !xmap && !ymap && mw == APP_RENDER_W && mh == APP_RENDER_H) {
        const uint16_t *m16 = (const uint16_t *)m->map;
        const uint32_t rare_id = RF_STATE_RARE16;
        const uint8_t *flags = m->state_flags;
        const uint32_t sc = m->state_count;
        if (x0 == 0 && y0 == 0 && x1 == APP_RENDER_W && y1 == APP_RENDER_H &&
            stride == (size_t)APP_RENDER_W && ((uintptr_t)target & 3u) == 0u) {
            /* Full-screen glint map: pair two pixels (32-bit map/destination
             * loads and stores), skip transparent/identity states, share one
             * table lookup when both ids match, and read rare rows from the
             * sequential packed array instead of the source atlas. */
            for (int y = 0; y < APP_RENDER_H; ++y) {
                const uint16_t *mrow = m16 + (size_t)y * (size_t)APP_RENDER_W;
                uint16_t *dst = target + (size_t)y * (size_t)APP_RENDER_W;
                for (int x = 0; x < APP_RENDER_W; x += 2) {
                    uint32_t ids;
                    memcpy(&ids, mrow + x, sizeof(ids));
                    const uint32_t id0 = ids & 0xffffu;
                    const uint32_t id1 = ids >> 16;
                    if (!(id0 | id1)) continue;
                    if (id0 && id0 == id1 && id0 != rare_id &&
                        (int)id0 <= table_states) {
                        if (flags && !flags[id0]) continue;
                        uint32_t d2;
                        memcpy(&d2, dst + x, sizeof(d2));
                        const uint8_t *tab =
                            table + (size_t)(id0 - 1u) * RF_STATE_TABLE_BYTES;
                        const uint16_t o0 = rf_state_blend_px((uint16_t)d2, tab);
                        const uint16_t o1 =
                            rf_state_blend_px((uint16_t)(d2 >> 16), tab);
                        d2 = (uint32_t)o0 | ((uint32_t)o1 << 16);
                        memcpy(dst + x, &d2, sizeof(d2));
                        blended += 2;
                        continue;
                    }
                    uint32_t d2;
                    memcpy(&d2, dst + x, sizeof(d2));
                    uint16_t o0 = (uint16_t)d2;
                    uint16_t o1 = (uint16_t)(d2 >> 16);
                    uint32_t seen = 0;
                    if (id0) {
                        if (id0 == rare_id) {
                            const uint32_t packed = rf_state_rare_packed_xy(m, x, y);
                            if (packed) {
                                o0 = rf_overlay_blend_white(o0, packed, ta);
                                seen |= 1u;
                            }
                        } else if ((int)id0 <= table_states) {
                            if (!flags || flags[id0]) {
                                o0 = rf_state_blend_px(
                                    o0, table + (size_t)(id0 - 1u) *
                                                    RF_STATE_TABLE_BYTES);
                                seen |= 1u;
                            }
                        } else if (rf_state_dense_rare_px(m, id0, &o0, ta)) {
                            seen |= 1u;
                        } else {
                            const uint32_t packed = id0 <= sc
                                ? (m->states ? m->states[id0 - 1u] : 0u)
                                : rf_state_packed_id(m, id0);
                            if (packed) {
                                o0 = rf_overlay_blend_white(o0, packed, ta);
                                seen |= 1u;
                            }
                        }
                    }
                    if (id1) {
                        if (id1 == rare_id) {
                            const uint32_t packed =
                                rf_state_rare_packed_xy(m, x + 1, y);
                            if (packed) {
                                o1 = rf_overlay_blend_white(o1, packed, ta);
                                seen |= 2u;
                            }
                        } else if ((int)id1 <= table_states) {
                            if (!flags || flags[id1]) {
                                o1 = rf_state_blend_px(
                                    o1, table + (size_t)(id1 - 1u) *
                                                    RF_STATE_TABLE_BYTES);
                                seen |= 2u;
                            }
                        } else if (rf_state_dense_rare_px(m, id1, &o1, ta)) {
                            seen |= 2u;
                        } else {
                            const uint32_t packed = id1 <= sc
                                ? (m->states ? m->states[id1 - 1u] : 0u)
                                : rf_state_packed_id(m, id1);
                            if (packed) {
                                o1 = rf_overlay_blend_white(o1, packed, ta);
                                seen |= 2u;
                            }
                        }
                    }
                    if (!seen) continue;
                    d2 = (uint32_t)o0 | ((uint32_t)o1 << 16);
                    memcpy(dst + x, &d2, sizeof(d2));
                    blended += (seen == 3u) ? 2u : 1u;
                }
            }
            return blended;
        }
        for (int y = y0; y < y1; ++y) {
            const uint16_t *mrow = m16 + (size_t)y * (size_t)APP_RENDER_W;
            uint16_t *dst = target + (size_t)y * stride;
            for (int x = x0; x < x1; ++x) {
                const uint32_t id = mrow[x];
                if (!id) continue;
                const uint16_t d = dst[x];
                if (id == rare_id) {
                    const uint32_t packed = rf_state_rare_packed_xy(m, x, y);
                    if (!packed) continue;
                    dst[x] = rf_overlay_blend_white(d, packed, ta);
                } else if ((int)id <= table_states) {
                    if (flags && !flags[id]) continue;
                    dst[x] = rf_state_blend_px(
                        d, table + (size_t)(id - 1U) * RF_STATE_TABLE_BYTES);
                } else {
                    uint16_t blended_px = d;
                    if (rf_state_dense_rare_px(m, id, &blended_px, ta)) {
                        dst[x] = blended_px;
                    } else {
                        const uint32_t packed = rf_state_packed_id(m, id);
                        if (!packed) continue;
                        if ((packed >> 24) * ta < 255U) continue;
                        dst[x] = rf_overlay_blend_white(d, packed, ta);
                    }
                }
                ++blended;
            }
        }
        return blended;
    }
    const uint8_t *m8 = wide ? NULL : (const uint8_t *)m->map;
    const uint16_t *m16 = wide ? (const uint16_t *)m->map : NULL;
    const uint32_t rare_id = wide ? RF_STATE_RARE16 : RF_STATE_RARE8;
    for (int y = y0; y < y1; ++y) {
        const int my = ymap ? (int)ymap[y] : (half ? (y >> 1) : y);
        if ((unsigned)my >= (unsigned)mh) continue;
        uint16_t *dst = target + (size_t)y * stride;
        for (int x = x0; x < x1; ++x) {
            const int mx = xmap ? (int)xmap[x] : (half ? (x >> 1) : x);
            if ((unsigned)mx >= (unsigned)mw) continue;
            const uint32_t mi = (uint32_t)my * (uint32_t)mw + (uint32_t)mx;
            const uint32_t id = wide ? (uint32_t)m16[mi] : (uint32_t)m8[mi];
            if (!id) continue;
            if (m->state_flags && id <= (uint32_t)table_states &&
                !m->state_flags[id]) {
                continue;
            }
            uint16_t d = dst[x];
            if (id == rare_id) {
                const uint32_t packed = rf_state_rare_packed_xy(m, mx, my);
                if (!packed) continue;
                dst[x] = rf_overlay_blend_white(d, packed, ta);
            } else if (wide && (int)id > table_states &&
                       rf_state_dense_rare_px(m, id, &d, ta)) {
                dst[x] = d;
            } else if (id > m->state_count) {
                const uint32_t packed = rf_state_packed_id(m, id);
                if (!packed) continue;
                dst[x] = rf_overlay_blend_white(d, packed, ta);
            } else {
                dst[x] = rf_state_blend_id(m, id, d, ta);
            }
            ++blended;
        }
    }
    return blended;
}

static int rf_prim_slot_lookup(const struct render_fast *fast, uint32_t idx)
{
    const uint32_t *pix = fast->rest_prim_pixels;
    uint32_t lo = 0, hi = fast->rest_prim_pixel_count;
    while (lo < hi) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        if (pix[mid] < idx) lo = mid + 1;
        else hi = mid;
    }
    if (lo < fast->rest_prim_pixel_count && pix[lo] == idx) return (int)lo;
    return -1;
}

static inline uint16_t rf_tick_mid_at(const rf_rest_tick_t *tick, uint32_t entry)
{
    return tick->mid[entry];
}

static inline bool rf_tick_final_differs(const rf_rest_tick_t *tick, uint32_t entry)
{
    return ((tick->final_bits[entry >> 5] >> (entry & 31u)) & 1u) != 0u;
}

/* Random-access final lookup (cold paths/debug). Hot tick fills walk the
 * bitset sequentially instead of ranking from the start each time. */
static inline uint16_t rf_tick_final_at(const rf_rest_tick_t *tick, uint32_t entry)
{
    const uint16_t mid = tick->mid[entry];
    if (!rf_tick_final_differs(tick, entry)) return mid;
    const uint32_t word = entry >> 5;
    uint32_t rank = 0;
    for (uint32_t w = 0; w < word; ++w) {
        rank += (uint32_t)__builtin_popcount(tick->final_bits[w]);
    }
    const uint32_t bit = entry & 31u;
    if (bit) {
        rank += (uint32_t)__builtin_popcount(
            tick->final_bits[word] & ((1u << bit) - 1u));
    }
    return tick->final_diff[rank];
}

static uint32_t rf_tick_delta_lookup(const rf_rest_tick_t *tick, uint32_t idx)
{
    if (!tick || !tick->run_count || !tick->runs) return 0xFFFFFFFFu;
    uint32_t lo = 0, hi = tick->run_count;
    while (lo < hi) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        if (tick->runs[mid].idx <= idx) lo = mid + 1;
        else hi = mid;
    }
    if (!lo) return 0xFFFFFFFFu;
    const rf_tick_run_t *r = &tick->runs[lo - 1u];
    const uint32_t d = idx - r->idx;
    if (d < (uint32_t)r->count) return (uint32_t)r->off + d;
    return 0xFFFFFFFFu;
}

/* Non-table sheen fallback (rare; draw_sheen normally hits the canonical
 * tables). Computes the exact layer order for one pixel: primitives over
 * base, glints if not yet applied, sheen, vignette. */
static inline bool rf_plate_mode_no_vig(int mode)
{
    return mode == RF_PLATE_SWAY_READY || mode == RF_PLATE_TAP_BASE ||
           mode == RF_PLATE_REST_TAP;
}

static inline uint16_t rf_plate_mid_value(struct render_fast *fast, uint32_t idx)
{
    if (fast->plate_mode == RF_PLATE_REST) {
        if (fast->rest_tick_active) {
            const uint32_t di = rf_tick_delta_lookup(fast->rest_tick_active, idx);
            if (di != 0xFFFFFFFFu) return rf_tick_mid_at(fast->rest_tick_active, di);
        } else {
            const int slot = rf_prim_slot_lookup(fast, idx);
            if (slot >= 0 && fast->rest_prim_state[slot]) {
                return rf_rest_apply_glints_idx(fast, idx, fast->rest_prim_buf[slot]);
            }
        }
        return fast->rest_mid_cur ? fast->rest_mid_cur[idx] : 0;
    }
    if (fast->plate_mode == RF_PLATE_REST_TAP) {
        const int slot = rf_prim_slot_lookup(fast, idx);
        const unsigned ta = fast->plate_glint_ta ? fast->plate_glint_ta : 41U;
        if (slot >= 0 && fast->rest_prim_state[slot]) {
            return rf_rest_apply_glints_idx_ta(fast, idx, fast->rest_prim_buf[slot], ta);
        }
        return fast->plate_mid_cur ? fast->plate_mid_cur[idx] : 0;
    }
    return fast->plate_mid_cur ? fast->plate_mid_cur[idx] : 0;
}

static inline void rf_rest_apply_sheen_packed(struct render_fast *fast, int x, int y,
                                              uint32_t packed, unsigned ta)
{
    const uint32_t idx = (uint32_t)y * (uint32_t)APP_RENDER_W + (uint32_t)x;
    uint16_t value = rf_plate_mid_value(fast, idx);
    value = rf_blend_white_a(value, packed, (packed >> 24) * ta);
    if (!rf_plate_mode_no_vig(fast->plate_mode)) {
        value = rf_rest_apply_vignette(fast, x, y, value);
    }
    fast->target[idx] = value;
}

static inline void rf_rest_apply_sheen(struct render_fast *fast, int x, int y, uint16_t src,
                                       unsigned raw_a, unsigned tr, unsigned tg, unsigned tb,
                                       unsigned ta, bool white)
{
    if (white) {
        rf_rest_apply_sheen_packed(fast, x, y, rf_pack_overlay(src, raw_a), ta);
        return;
    }
    const uint32_t idx = (uint32_t)y * (uint32_t)APP_RENDER_W + (uint32_t)x;
    uint16_t value = rf_plate_mid_value(fast, idx);
    value = rf_texture_blend(value, src, raw_a, tr, tg, tb, ta, false);
    if (!rf_plate_mode_no_vig(fast->plate_mode)) {
        value = rf_rest_apply_vignette(fast, x, y, value);
    }
    fast->target[idx] = value;
}

/* ---------------- Engine-identical rational sampling ---------------- */

typedef struct {
    int value, base, remainder, denominator, error;
} rf_sample_step_t;

static rf_sample_step_t rf_sample_step(int start, int numerator, int denominator)
{
    int64_t scaled = (int64_t)start * numerator;
    return (rf_sample_step_t){.value = (int)(scaled / denominator),
                              .base = numerator / denominator,
                              .remainder = numerator % denominator,
                              .denominator = denominator,
                              .error = (int)(scaled % denominator)};
}

static inline int rf_sample_next(rf_sample_step_t *step)
{
    int value = step->value;
    step->value += step->base;
    step->error += step->remainder;
    if (step->error >= step->denominator) {
        ++step->value;
        step->error -= step->denominator;
    }
    return value;
}

/* ---------------- precomputed rotated-band tables ---------------- */

static void rf_sheen_table_free(rf_sheen_table_t *t)
{
    if (!t) return;
    if (t->spans) rf_psram_free(t->spans);
    if (t->state) rf_psram_free(t->state);
    if (t->packed_fb) rf_psram_free(t->packed_fb);
    if (t->states) rf_hot_free(t->states);
    if (t->blend_table) rf_hot_free(t->blend_table);
    memset(t, 0, sizeof(*t));
}

/* Prepare the per-state exact blend table for one sheen layer alpha.
 * Returns the table base, or NULL when the table has no state program. */
static const uint8_t *rf_sheen_state_prepare(rf_sheen_table_t *t, unsigned ta)
{
    if (!t || !t->valid || !t->state_count || !t->states || !t->blend_table) return NULL;
    if (!t->blend_valid || t->blend_ta != (uint8_t)ta) {
        for (uint32_t s = 0; s < t->state_count; ++s) {
            rf_fill_state_blend(t->blend_table + (size_t)s * RF_STATE_TABLE_BYTES,
                                t->states[s], ta);
        }
        t->blend_ta = (uint8_t)ta;
        t->blend_valid = true;
    }
    return t->blend_table;
}

/* Same Pillow rotate(expand=True) bounds math as render_scene.c. */
static void rf_pil_rot_bounds(int w, int h, double rot_design, int *nw, int *nh)
{
    const double rad = 3.14159265358979323846 / 180.0;
    double ang = -rot_design * rad;
    double c = round(cos(ang) * 1e15) / 1e15;
    double s = round(sin(ang) * 1e15) / 1e15;
    double cx = w * 0.5, cy = h * 0.5;
    static const double px[4] = {0.0, 1.0, 1.0, 0.0};
    static const double py[4] = {0.0, 0.0, 1.0, 1.0};
    double minx = 1e30, maxx = -1e30, miny = 1e30, maxy = -1e30;
    for (int i = 0; i < 4; ++i) {
        double dx = px[i] * w - cx;
        double dy = py[i] * h - cy;
        double tx = c * dx + s * dy + cx;
        double ty = -s * dx + c * dy + cy;
        if (tx < minx) minx = tx;
        if (tx > maxx) maxx = tx;
        if (ty < miny) miny = ty;
        if (ty > maxy) maxy = ty;
    }
    *nw = (int)ceil(maxx) - (int)floor(minx);
    *nh = (int)ceil(maxy) - (int)floor(miny);
}

/* Build the canonical compact span program for one rotated rest band. The
 * canonical dest holds only the fractional part produced by r_blit_center
 * (0 or 0.5); every actual frame differs by an exact integer translation.
 * Only source pixels with non-zero alpha are stored, grouped into horizontal
 * spans, with a per-pixel state byte indexing an exact internal blend table. */
static bool rf_sheen_table_build(rf_sheen_table_t *t, const rf_atlas_t *atlas, int atlas_idx,
                                 int source_x, int source_y, int sw, int sh,
                                 bool frame_opaque, float adw, float adh, float rotation,
                                 float origin_x, float origin_y)
{
    memset(t, 0, sizeof(*t));
    if (!atlas || !atlas->valid || sw <= 0 || sh <= 0 || sw > 511 || sh > 511) {
        return false;
    }
    int nw = 0, nh = 0;
    rf_pil_rot_bounds((int)adw, (int)adh, (double)(-rotation), &nw, &nh);
    const float canon_x = (nw & 1) ? 0.5f : 0.0f;
    const float canon_y = (nh & 1) ? 0.5f : 0.0f;
    const float rad = (fabsf(rotation) >= 360.0f ? fmodf(rotation, 360.0f) : rotation) *
                      0.01745329252f;
    const float cs = cosf(rad), sn = sinf(rad);
    const float swf = (float)sw, shf = (float)sh;
    float minx = INFINITY, miny = INFINITY, maxx = -INFINITY, maxy = -INFINITY;
    for (int i = 0; i < 4; ++i) {
        float lx = ((i & 1) ? adw : 0.0f) - origin_x;
        float ly = ((i & 2) ? adh : 0.0f) - origin_y;
        float x = canon_x + lx * cs - ly * sn;
        float y = canon_y + lx * sn + ly * cs;
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
    }
    const int y0c = (int)ceilf(miny - 0.5f) - 3;
    const int y1c = (int)ceilf(maxy - 0.5f) + 3;
    const int rows = y1c - y0c;
    if (rows <= 0 || rows > 4096) return false;
    t->source_x = source_x;
    t->source_y = source_y;
    t->sw = sw;
    t->sh = sh;
    t->atlas_idx = atlas_idx;
    t->adw = adw;
    t->adh = adh;
    t->rotation = rotation;
    t->origin_x = origin_x;
    t->origin_y = origin_y;
    t->canon_dest_x = canon_x;
    t->canon_dest_y = canon_y;
    t->y_base = y0c;
    t->rows = rows;
    t->frame_opaque = frame_opaque;
    const int atlas_w = atlas->width, atlas_h = atlas->height;
    const uint8_t *atlas_alpha = atlas->alpha;
    const uint16_t *atlas_rgb = atlas->rgb;
    uint16_t *row_spans = rf_psram_alloc((size_t)rows * sizeof(uint16_t));
    if (!row_spans) {
        rf_sheen_table_free(t);
        return false;
    }
    uint32_t uniq[RF_SHEEN_MAX_STATES];
    uint32_t uniq_n = 0;
    bool uniq_overflow = false;
    /* Pass 1: count valid pixels/spans per row and collect unique states. */
    uint64_t total = 0, total_spans = 0;
    for (int r = 0; r < rows; ++r) {
        const int yc = y0c + r;
        const float dy = (float)yc + 0.5f - canon_y;
        const float lx_const = dy * sn + origin_x;
        const float ly_const = dy * cs + origin_y;
        float tlo = -1e30f, thi = 1e30f;
        bool span_ok = true;
        if (cs > 1e-7f) {
            float l = (0.0f - lx_const) / cs;
            float h = (adw - lx_const) / cs;
            if (l > tlo) tlo = l;
            if (h < thi) thi = h;
        } else if (cs < -1e-7f) {
            float l = (adw - lx_const) / cs;
            float h = (0.0f - lx_const) / cs;
            if (l > tlo) tlo = l;
            if (h < thi) thi = h;
        } else if (!(lx_const >= 0.0f && lx_const < adw)) {
            span_ok = false;
        }
        if (span_ok) {
            const float ay = -sn;
            if (ay > 1e-7f) {
                float l = (0.0f - ly_const) / ay;
                float h = (adh - ly_const) / ay;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (ay < -1e-7f) {
                float l = (adh - ly_const) / ay;
                float h = (0.0f - ly_const) / ay;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (!(ly_const >= 0.0f && ly_const < adh)) {
                span_ok = false;
            }
        }
        int xa = 0, xb = 0;
        if (span_ok && tlo < thi) {
            xa = (int)floorf(tlo + canon_x - 0.5f) - 1;
            xb = (int)ceilf(thi + canon_x - 0.5f) + 1;
        }
        uint32_t count = 0, spans = 0;
        bool prev_valid = false;
        if (xb > xa) {
            for (int xc = xa; xc < xb; ++xc) {
                const float dx = (float)xc + 0.5f - canon_x;
                const float lx = dx * cs + dy * sn + origin_x;
                const float ly = -dx * sn + dy * cs + origin_y;
                bool valid = false;
                if (!(lx < 0.0f || ly < 0.0f || lx >= adw || ly >= adh)) {
                    const int sx = (int)((lx * swf) / adw);
                    const int sy = (int)((ly * shf) / adh);
                    if ((unsigned)sx < (unsigned)sw && (unsigned)sy < (unsigned)sh) {
                        const int ax = source_x + sx, ay = source_y + sy;
                        if (ax >= 0 && ay >= 0 && ax < atlas_w && ay < atlas_h) {
                            const size_t si = (size_t)ay * (size_t)atlas_w + (size_t)ax;
                            const unsigned raw_a = frame_opaque ? 255U
                                : (atlas_alpha ? atlas_alpha[si] : 255U);
                            if (raw_a) {
                                valid = true;
                                const uint32_t packed = rf_pack_overlay(atlas_rgb[si], raw_a);
                                if (!uniq_overflow) {
                                    uint32_t u = 0;
                                    while (u < uniq_n && uniq[u] != packed) ++u;
                                    if (u == uniq_n) {
                                        if (uniq_n < RF_SHEEN_MAX_STATES) uniq[uniq_n++] = packed;
                                        else uniq_overflow = true;
                                    }
                                }
                            }
                        }
                    }
                }
                if (valid) {
                    ++count;
                    if (!prev_valid) ++spans;
                    prev_valid = true;
                } else {
                    prev_valid = false;
                }
            }
        }
        if (total + count > 0x7FFFFFFFu || total_spans + spans > 0x7FFFFFFFu) {
            rf_psram_free(row_spans);
            rf_sheen_table_free(t);
            return false;
        }
        row_spans[r] = (uint16_t)spans;
        total += count;
        total_spans += spans;
    }
    t->pix_count = (uint32_t)total;
    t->span_count = (uint32_t)total_spans;
    uint16_t max_row_spans = 0;
    for (int r = 0; r < rows; ++r) {
        if (row_spans[r] > max_row_spans) max_row_spans = row_spans[r];
    }
    t->max_row_spans = max_row_spans;
    bool all_fallback = uniq_overflow || uniq_n == 0;
    if (total) {
        t->spans = rf_psram_alloc((size_t)total_spans * sizeof(rf_sheen_span_t));
        t->state = rf_psram_alloc((size_t)total);
        if (all_fallback) {
            t->packed_fb = rf_psram_alloc((size_t)total * sizeof(uint32_t));
        }
        if (!t->spans || !t->state || (all_fallback && !t->packed_fb)) {
            rf_psram_free(row_spans);
            rf_sheen_table_free(t);
            return false;
        }
        uint32_t span_i = 0, pix_i = 0;
        /* Pass 2: emit spans + per-pixel state bytes (in the same order). */
        for (int r = 0; r < rows; ++r) {
            const uint32_t expect_spans = row_spans[r];
            if (!expect_spans) continue;
            if (expect_spans > t->max_row_spans) {
                t->max_row_spans = (uint16_t)(expect_spans > 0xffffu ? 0xffffu : expect_spans);
            }
            const int yc = y0c + r;
            const float dy = (float)yc + 0.5f - canon_y;
            const float lx_const = dy * sn + origin_x;
            const float ly_const = dy * cs + origin_y;
            float tlo = -1e30f, thi = 1e30f;
            bool span_ok = true;
            if (cs > 1e-7f) {
                float l = (0.0f - lx_const) / cs;
                float h = (adw - lx_const) / cs;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (cs < -1e-7f) {
                float l = (adw - lx_const) / cs;
                float h = (0.0f - lx_const) / cs;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (!(lx_const >= 0.0f && lx_const < adw)) {
                span_ok = false;
            }
            if (span_ok) {
                const float ay = -sn;
                if (ay > 1e-7f) {
                    float l = (0.0f - ly_const) / ay;
                    float h = (adh - ly_const) / ay;
                    if (l > tlo) tlo = l;
                    if (h < thi) thi = h;
                } else if (ay < -1e-7f) {
                    float l = (adh - ly_const) / ay;
                    float h = (0.0f - ly_const) / ay;
                    if (l > tlo) tlo = l;
                    if (h < thi) thi = h;
                } else if (!(ly_const >= 0.0f && ly_const < adh)) {
                    span_ok = false;
                }
            }
            int xa = 0, xb = 0;
            if (span_ok && tlo < thi) {
                xa = (int)floorf(tlo + canon_x - 0.5f) - 1;
                xb = (int)ceilf(thi + canon_x - 0.5f) + 1;
            }
            uint32_t row_span_i = span_i;
            bool in_span = false;
            for (int xc = xa; xc < xb; ++xc) {
                const float dx = (float)xc + 0.5f - canon_x;
                const float lx = dx * cs + dy * sn + origin_x;
                const float ly = -dx * sn + dy * cs + origin_y;
                uint32_t packed = 0;
                bool valid = false;
                if (!(lx < 0.0f || ly < 0.0f || lx >= adw || ly >= adh)) {
                    const int sx = (int)((lx * swf) / adw);
                    const int sy = (int)((ly * shf) / adh);
                    if ((unsigned)sx < (unsigned)sw && (unsigned)sy < (unsigned)sh) {
                        const int ax = source_x + sx, ay = source_y + sy;
                        if (ax >= 0 && ay >= 0 && ax < atlas_w && ay < atlas_h) {
                            const size_t si = (size_t)ay * (size_t)atlas_w + (size_t)ax;
                            const unsigned raw_a = frame_opaque ? 255U
                                : (atlas_alpha ? atlas_alpha[si] : 255U);
                            if (raw_a) {
                                valid = true;
                                packed = rf_pack_overlay(atlas_rgb[si], raw_a);
                            }
                        }
                    }
                }
                if (!valid) {
                    in_span = false;
                    continue;
                }
                if (!in_span) {
                    if (span_i >= t->span_count) {
                        rf_psram_free(row_spans);
                        rf_sheen_table_free(t);
                        return false;
                    }
                    rf_sheen_span_t *sp = &t->spans[span_i++];
                    sp->y = (int16_t)yc;
                    sp->x0 = (int16_t)xc;
                    sp->count = 0;
                    sp->off = pix_i;
                    in_span = true;
                }
                t->spans[span_i - 1].count++;
                uint8_t state_id = RF_SHEEN_STATE_FALLBACK;
                if (!all_fallback) {
                    uint32_t u = 0;
                    while (u < uniq_n && uniq[u] != packed) ++u;
                    state_id = (uint8_t)u;
                }
                t->state[pix_i] = state_id;
                if (all_fallback) t->packed_fb[pix_i] = packed;
                ++pix_i;
            }
            if (span_i - row_span_i != expect_spans) {
                rf_psram_free(row_spans);
                rf_sheen_table_free(t);
                return false;
            }
        }
        if (pix_i != t->pix_count || span_i != t->span_count) {
            rf_psram_free(row_spans);
            rf_sheen_table_free(t);
            return false;
        }
        if (!all_fallback) {
            t->states = rf_hot_alloc((size_t)uniq_n * sizeof(uint32_t));
            t->blend_table = rf_hot_alloc((size_t)uniq_n * RF_STATE_TABLE_BYTES);
            if (t->states && t->blend_table) {
                memcpy(t->states, uniq, (size_t)uniq_n * sizeof(uint32_t));
                t->state_count = (uint16_t)uniq_n;
            } else {
                rf_psram_free(row_spans);
                rf_sheen_table_free(t);
                return false;
            }
            t->blend_valid = false;
        }
    }
    rf_psram_free(row_spans);
    t->valid = true;
    return true;
}

static void rf_petal_table_free(rf_petal_table_t *t)
{
    if (!t) return;
    if (t->spans) rf_psram_free(t->spans);
    if (t->rgb) rf_psram_free(t->rgb);
    if (t->alpha) rf_psram_free(t->alpha);
    memset(t, 0, sizeof(*t));
}

static bool rf_petal_table_build(rf_petal_table_t *t, const rf_atlas_t *atlas,
                                 int atlas_idx, int source_x, int source_y, int sw,
                                 int sh, bool frame_opaque, bool flip_x, float adw,
                                 float adh, float rotation, float origin_x,
                                 float origin_y, uint8_t tr, uint8_t tg, uint8_t tb)
{
    memset(t, 0, sizeof(*t));
    if (!atlas || !atlas->valid || sw <= 0 || sh <= 0 || sw > 512 || sh > 512) {
        return false;
    }
    int nw = 0, nh = 0;
    rf_pil_rot_bounds((int)adw, (int)adh, (double)(-rotation), &nw, &nh);
    const float canon_x = (nw & 1) ? 0.5f : 0.0f;
    const float canon_y = (nh & 1) ? 0.5f : 0.0f;
    const float rad = (fabsf(rotation) >= 360.0f ? fmodf(rotation, 360.0f) : rotation) *
                      0.01745329252f;
    const float cs = cosf(rad), sn = sinf(rad);
    const float swf = (float)sw, shf = (float)sh;
    float minx = INFINITY, miny = INFINITY, maxx = -INFINITY, maxy = -INFINITY;
    for (int i = 0; i < 4; ++i) {
        float lx = ((i & 1) ? adw : 0.0f) - origin_x;
        float ly = ((i & 2) ? adh : 0.0f) - origin_y;
        float x = canon_x + lx * cs - ly * sn;
        float y = canon_y + lx * sn + ly * cs;
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
    }
    const int y0c = (int)ceilf(miny - 0.5f) - 3;
    const int y1c = (int)ceilf(maxy - 0.5f) + 3;
    const int rows = y1c - y0c;
    if (rows <= 0 || rows > 4096) return false;
    t->source_x = source_x;
    t->source_y = source_y;
    t->sw = sw;
    t->sh = sh;
    t->atlas_idx = atlas_idx;
    t->frame_opaque = frame_opaque;
    t->flip_x = flip_x;
    t->adw = adw;
    t->adh = adh;
    t->rotation = rotation;
    t->origin_x = origin_x;
    t->origin_y = origin_y;
    t->canon_dest_x = canon_x;
    t->canon_dest_y = canon_y;
    t->y_base = y0c;
    t->rows = rows;
    t->tint_r = tr;
    t->tint_g = tg;
    t->tint_b = tb;
    const int atlas_w = atlas->width, atlas_h = atlas->height;
    const uint8_t *atlas_alpha = atlas->alpha;
    uint16_t *row_spans = rf_psram_alloc((size_t)rows * sizeof(uint16_t));
    if (!row_spans) {
        rf_petal_table_free(t);
        return false;
    }
    uint64_t total = 0, total_spans = 0;
    for (int r = 0; r < rows; ++r) {
        const int yc = y0c + r;
        const float dy = (float)yc + 0.5f - canon_y;
        const float lx_const = dy * sn + origin_x;
        const float ly_const = dy * cs + origin_y;
        float tlo = -1e30f, thi = 1e30f;
        bool span_ok = true;
        if (cs > 1e-7f) {
            float l = (0.0f - lx_const) / cs, h = (adw - lx_const) / cs;
            if (l > tlo) tlo = l;
            if (h < thi) thi = h;
        } else if (cs < -1e-7f) {
            float l = (adw - lx_const) / cs, h = (0.0f - lx_const) / cs;
            if (l > tlo) tlo = l;
            if (h < thi) thi = h;
        } else if (!(lx_const >= 0.0f && lx_const < adw)) {
            span_ok = false;
        }
        if (span_ok) {
            const float ay = -sn;
            if (ay > 1e-7f) {
                float l = (0.0f - ly_const) / ay, h = (adh - ly_const) / ay;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (ay < -1e-7f) {
                float l = (adh - ly_const) / ay, h = (0.0f - ly_const) / ay;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (!(ly_const >= 0.0f && ly_const < adh)) {
                span_ok = false;
            }
        }
        int xa = 0, xb = 0;
        if (span_ok && tlo < thi) {
            xa = (int)floorf(tlo + canon_x - 0.5f) - 1;
            xb = (int)ceilf(thi + canon_x - 0.5f) + 1;
        }
        uint32_t count = 0, spans = 0;
        bool prev_valid = false;
        for (int xc = xa; xc < xb; ++xc) {
            const float dx = (float)xc + 0.5f - canon_x;
            const float lx = dx * cs + dy * sn + origin_x;
            const float ly = -dx * sn + dy * cs + origin_y;
            bool valid = false;
            if (!(lx < 0.0f || ly < 0.0f || lx >= adw || ly >= adh)) {
                int sx = (int)((lx * swf) / adw);
                int sy = (int)((ly * shf) / adh);
                if (flip_x) sx = sw - 1 - sx;
                sx += source_x;
                sy += source_y;
                if ((unsigned)sx < (unsigned)atlas_w &&
                    (unsigned)sy < (unsigned)atlas_h) {
                    const size_t si = (size_t)sy * (size_t)atlas_w + (size_t)sx;
                    const unsigned raw_a =
                        frame_opaque ? 255U : (atlas_alpha ? atlas_alpha[si] : 255U);
                    valid = raw_a != 0u;
                }
            }
            if (valid) {
                ++count;
                if (!prev_valid) ++spans;
                prev_valid = true;
            } else {
                prev_valid = false;
            }
        }
        if (total + count > 0x7FFFFFFFu || total_spans + spans > 0x7FFFFFFFu) {
            rf_psram_free(row_spans);
            rf_petal_table_free(t);
            return false;
        }
        row_spans[r] = (uint16_t)spans;
        total += count;
        total_spans += spans;
    }
    t->pix_count = (uint32_t)total;
    t->span_count = (uint32_t)total_spans;
    if (total) {
        t->spans = rf_psram_alloc((size_t)total_spans * sizeof(rf_sheen_span_t));
        t->rgb = rf_psram_alloc((size_t)total * sizeof(uint16_t));
        t->alpha = rf_psram_alloc((size_t)total);
        if (!t->spans || !t->rgb || !t->alpha) {
            rf_psram_free(row_spans);
            rf_petal_table_free(t);
            return false;
        }
        uint32_t span_i = 0, pix_i = 0;
        for (int r = 0; r < rows; ++r) {
            const uint32_t expect_spans = row_spans[r];
            if (!expect_spans) continue;
            const int yc = y0c + r;
            const float dy = (float)yc + 0.5f - canon_y;
            const float lx_const = dy * sn + origin_x;
            const float ly_const = dy * cs + origin_y;
            float tlo = -1e30f, thi = 1e30f;
            bool span_ok = true;
            if (cs > 1e-7f) {
                float l = (0.0f - lx_const) / cs, h = (adw - lx_const) / cs;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (cs < -1e-7f) {
                float l = (adw - lx_const) / cs, h = (0.0f - lx_const) / cs;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (!(lx_const >= 0.0f && lx_const < adw)) {
                span_ok = false;
            }
            if (span_ok) {
                const float ay = -sn;
                if (ay > 1e-7f) {
                    float l = (0.0f - ly_const) / ay, h = (adh - ly_const) / ay;
                    if (l > tlo) tlo = l;
                    if (h < thi) thi = h;
                } else if (ay < -1e-7f) {
                    float l = (adh - ly_const) / ay, h = (0.0f - ly_const) / ay;
                    if (l > tlo) tlo = l;
                    if (h < thi) thi = h;
                } else if (!(ly_const >= 0.0f && ly_const < adh)) {
                    span_ok = false;
                }
            }
            int xa = 0, xb = 0;
            if (span_ok && tlo < thi) {
                xa = (int)floorf(tlo + canon_x - 0.5f) - 1;
                xb = (int)ceilf(thi + canon_x - 0.5f) + 1;
            }
            uint32_t row_span_i = span_i;
            bool in_span = false;
            for (int xc = xa; xc < xb; ++xc) {
                const float dx = (float)xc + 0.5f - canon_x;
                const float lx = dx * cs + dy * sn + origin_x;
                const float ly = -dx * sn + dy * cs + origin_y;
                uint16_t rgbv = 0;
                uint8_t raw_a = 0;
                bool valid = false;
                if (!(lx < 0.0f || ly < 0.0f || lx >= adw || ly >= adh)) {
                    int sx = (int)((lx * swf) / adw);
                    int sy = (int)((ly * shf) / adh);
                    if (flip_x) sx = sw - 1 - sx;
                    sx += source_x;
                    sy += source_y;
                    if ((unsigned)sx < (unsigned)atlas_w &&
                        (unsigned)sy < (unsigned)atlas_h) {
                        const size_t si = (size_t)sy * (size_t)atlas_w + (size_t)sx;
                        raw_a = (uint8_t)(frame_opaque
                            ? 255U : (atlas_alpha ? atlas_alpha[si] : 255U));
                        if (raw_a) {
                            rgbv = atlas->rgb[si];
                            valid = true;
                        }
                    }
                }
                if (!valid) {
                    in_span = false;
                    continue;
                }
                if (!in_span) {
                    if (span_i >= t->span_count) {
                        rf_psram_free(row_spans);
                        rf_petal_table_free(t);
                        return false;
                    }
                    rf_sheen_span_t *sp = &t->spans[span_i++];
                    sp->y = (int16_t)yc;
                    sp->x0 = (int16_t)xc;
                    sp->count = 0;
                    sp->off = pix_i;
                    in_span = true;
                }
                t->spans[span_i - 1u].count++;
                t->rgb[pix_i] = rgbv;
                t->alpha[pix_i] = (uint8_t)raw_a;
                ++pix_i;
            }
            if (span_i - row_span_i != expect_spans) {
                rf_psram_free(row_spans);
                rf_petal_table_free(t);
                return false;
            }
        }
        if (pix_i != t->pix_count || span_i != t->span_count) {
            rf_psram_free(row_spans);
            rf_petal_table_free(t);
            return false;
        }
    }
    rf_psram_free(row_spans);
    t->valid = true;
    return true;
}

typedef struct {
    const rf_sheen_table_t *t;
    const uint8_t *blend_base; /* prepared per-state table base, or NULL */
    const uint8_t *state_tab;  /* table for current pixel's state, or NULL */
    int shift_x, shift_y;
    unsigned ta;
    uint32_t span_i, k;
    bool active;
    bool has;
    uint32_t idx;
    uint32_t packed;
    int x, y;
    uint8_t state;
} rf_sheen_iter_t;

static void rf_sheen_iter_advance(rf_sheen_iter_t *it)
{
    it->has = false;
    if (!it->active) return;
    const rf_sheen_table_t *t = it->t;
    while (it->span_i < t->span_count) {
        const rf_sheen_span_t *sp = &t->spans[it->span_i];
        const int y = (int)sp->y + it->shift_y;
        if (y < 0) {
            it->span_i++;
            it->k = 0;
            continue;
        }
        if (y >= APP_RENDER_H) {
            it->active = false;
            return;
        }
        while (it->k < sp->count) {
            const uint32_t off = sp->off + it->k;
            const int x = (int)sp->x0 + (int)it->k + it->shift_x;
            it->k++;
            if ((unsigned)x >= (unsigned)APP_RENDER_W) continue;
            it->x = x;
            it->y = y;
            it->idx = (uint32_t)y * (uint32_t)APP_RENDER_W + (uint32_t)x;
            const uint8_t st = t->state[off];
            it->state = st;
            if (it->blend_base && st < t->state_count) {
                it->state_tab = it->blend_base + (size_t)st * RF_STATE_TABLE_BYTES;
            } else {
                it->state_tab = NULL;
                if (t->states && st < t->state_count) it->packed = t->states[st];
                else it->packed = t->packed_fb ? t->packed_fb[off] : 0;
            }
            it->has = true;
            return;
        }
        it->span_i++;
        it->k = 0;
    }
    it->active = false;
}

static void rf_sheen_iter_init(rf_sheen_iter_t *it, const rf_sheen_table_t *t,
                               int shift_x, int shift_y, unsigned ta,
                               const uint8_t *blend_base)
{
    memset(it, 0, sizeof(*it));
    it->t = t;
    it->shift_x = shift_x;
    it->shift_y = shift_y;
    it->ta = ta;
    it->blend_base = blend_base;
    it->active = t && t->valid && t->pix_count > 0;
    rf_sheen_iter_advance(it);
}

static void rf_sheen_iters_init(struct render_fast *fast, rf_sheen_iter_t *its,
                                const rf_sheen_pending_t *pend, int np)
{
    for (int i = 0; i < np; ++i) {
        rf_sheen_table_t *t =
            (pend[i].table >= 0 && pend[i].table < RF_SHEEN_TABLE_COUNT)
                ? &fast->sheen_tables[pend[i].table]
                : NULL;
        const uint8_t *base = NULL;
        if (t) {
            bool conflict = false;
            for (int j = 0; j < i; ++j) {
                if (its[j].t == t && its[j].ta != pend[i].ta) {
                    conflict = true;
                    break;
                }
            }
            if (!conflict) base = rf_sheen_state_prepare(t, pend[i].ta);
        }
        rf_sheen_iter_init(&its[i], t, pend[i].shift_x, pend[i].shift_y, pend[i].ta, base);
    }
}

static inline uint16_t rf_sheen_apply_px(const rf_sheen_iter_t *it, uint16_t value)
{
    if (it->state_tab) return rf_state_blend_px(value, it->state_tab);
    if (!it->packed) return value;
    return rf_blend_white_a(value, it->packed, (it->packed >> 24) * it->ta);
}

/* Lightweight inlined pixel stream over a sheen span program used by the
 * hot finish loops. Spans are already sorted by (y, x), so consumers can
 * merge one or two streams by comparing their next screen index directly. */
typedef struct {
    const rf_sheen_table_t *t;
    const uint8_t *blend_base;
    int shift_x, shift_y;
    unsigned ta;
    uint32_t span_i;
    uint32_t rem;
    uint32_t off;
    uint32_t row_base;
    int x, y, px;
    const uint8_t *tab;
    uint32_t packed;
    uint32_t idx;
    bool has;
} rf_stream_t;

static inline void rf_stream_next(rf_stream_t *s)
{
    const rf_sheen_table_t *t = s->t;
    for (;;) {
        if (s->rem) {
            const int x = s->x++;
            const uint32_t off = s->off++;
            s->rem--;
            if ((unsigned)x >= (unsigned)APP_RENDER_W) continue;
            s->idx = s->row_base + (uint32_t)x;
            s->px = x;
            const uint8_t st = t->state[off];
            if (s->blend_base && st < t->state_count) {
                s->tab = s->blend_base + (size_t)st * RF_STATE_TABLE_BYTES;
                s->packed = 0;
            } else {
                s->tab = NULL;
                if (t->states && st < t->state_count) s->packed = t->states[st];
                else s->packed = t->packed_fb ? t->packed_fb[off] : 0;
            }
            s->has = true;
            return;
        }
        if (s->span_i >= t->span_count) {
            s->has = false;
            return;
        }
        const rf_sheen_span_t *sp = &t->spans[s->span_i++];
        const int y = (int)sp->y + s->shift_y;
        if (y < 0) continue;
        if (y >= APP_RENDER_H) {
            s->has = false;
            return;
        }
        s->y = y;
        s->row_base = (uint32_t)y * (uint32_t)APP_RENDER_W;
        s->x = (int)sp->x0 + s->shift_x;
        s->rem = sp->count;
        s->off = sp->off;
    }
}

static inline void rf_stream_init(rf_stream_t *s, struct render_fast *fast,
                                  int layer, const rf_sheen_pending_t *pend)
{
    memset(s, 0, sizeof(*s));
    const rf_sheen_pending_t *p = &pend[layer];
    if (p->table < 0 || p->table >= RF_SHEEN_TABLE_COUNT) return;
    rf_sheen_table_t *t = &fast->sheen_tables[p->table];
    if (!t->valid || !t->pix_count) return;
    const uint8_t *base = NULL;
    bool conflict = false;
    for (int j = 0; j < layer; ++j) {
        if (pend[j].table == p->table && pend[j].ta != p->ta) {
            conflict = true;
            break;
        }
    }
    if (!conflict) base = rf_sheen_state_prepare(t, p->ta);
    s->t = t;
    s->blend_base = base;
    s->shift_x = p->shift_x;
    s->shift_y = p->shift_y;
    s->ta = p->ta;
    rf_stream_next(s);
}

static inline uint16_t rf_stream_apply(const rf_stream_t *s, uint16_t value)
{
    if (s->tab) return rf_state_blend_px(value, s->tab);
    if (!s->packed) return value;
    return rf_blend_white_a(value, s->packed, (s->packed >> 24) * s->ta);
}

/* Apply all queued sheen layers sequentially over target (layers in draw
 * order; each layer reads the already-updated destination so overlapping
 * bands compose in exact order). Used when no primitives/vignette need to be
 * merged per pixel. */
static void rf_sheen_apply_layers_target(struct render_fast *fast, uint16_t *target,
                                         const rf_sheen_pending_t *pend, int np)
{
    for (int i = 0; i < np; ++i) {
        const rf_sheen_pending_t *p = &pend[i];
        if (p->table < 0 || p->table >= RF_SHEEN_TABLE_COUNT) continue;
        rf_sheen_table_t *t = &fast->sheen_tables[p->table];
        if (!t->valid || !t->pix_count) continue;
        const uint8_t *base = rf_sheen_state_prepare(t, p->ta);
        const int sx = p->shift_x, sy = p->shift_y;
        const uint32_t sc = t->state_count;
        const bool has_states = t->states != NULL;
        for (uint32_t si = 0; si < t->span_count; ++si) {
            const rf_sheen_span_t *sp = &t->spans[si];
            const int y = (int)sp->y + sy;
            if (y < 0) continue;
            if (y >= APP_RENDER_H) break;
            const int xa0 = (int)sp->x0 + sx;
            int k0 = 0;
            int k1 = (int)sp->count;
            if (xa0 < 0) k0 = -xa0;
            if (xa0 + k1 > APP_RENDER_W) k1 = APP_RENDER_W - xa0;
            if (k0 >= k1) continue;
            uint16_t *row = target + (size_t)y * (size_t)APP_RENDER_W +
                            (size_t)(xa0 + k0);
            const uint8_t *st_arr = t->state + sp->off;
            for (int k = k0; k < k1; ++k) {
                const uint8_t st = st_arr[k];
                uint16_t v = row[k - k0];
                if (base && st < sc) {
                    v = rf_state_blend_px(v, base + (size_t)st * RF_STATE_TABLE_BYTES);
                } else {
                    uint32_t packed = 0;
                    if (has_states && st < sc) packed = t->states[st];
                    else if (t->packed_fb) packed = t->packed_fb[sp->off + (uint32_t)k];
                    if (packed) v = rf_blend_white_a(v, packed, (packed >> 24) * p->ta);
                }
                row[k - k0] = v;
            }
        }
    }
}

typedef struct {
    int shift_x, shift_y;
    const rf_sheen_table_t *table;
} rf_sheen_match_t;

static const rf_sheen_match_t *rf_sheen_lookup(const struct render_fast *fast,
                                               const rf_frame_t *fr, int source_x,
                                               int source_y, int sw, int sh, float adw,
                                               float adh, float rotation, float origin_x,
                                               float origin_y, float dest_x, float dest_y,
                                               rf_sheen_match_t *scratch)
{
    for (int i = 0; i < RF_SHEEN_TABLE_COUNT; ++i) {
        const rf_sheen_table_t *t = &fast->sheen_tables[i];
        if (!t->valid) continue;
        if (t->source_x != source_x || t->source_y != source_y || t->sw != sw ||
            t->sh != sh || t->atlas_idx != (int)fr->atlas ||
            t->frame_opaque != (fr->opaque != 0) || t->adw != adw || t->adh != adh ||
            t->rotation != rotation || t->origin_x != origin_x ||
            t->origin_y != origin_y) {
            continue;
        }
        const double dxv = (double)dest_x - (double)t->canon_dest_x;
        const double dyv = (double)dest_y - (double)t->canon_dest_y;
        const double rx = round(dxv), ry = round(dyv);
        if (fabs(dxv - rx) > 1e-6 || fabs(dyv - ry) > 1e-6) continue;
        if (rx < -32768.0 || rx > 32767.0 || ry < -32768.0 || ry > 32767.0) continue;
        scratch->shift_x = (int)rx;
        scratch->shift_y = (int)ry;
        scratch->table = t;
        return scratch;
    }
    return NULL;
}

/* Rest-pass texture blit: samples identically to the Engine path but feeds
 * sheen bands into the rest state machine (glints -> sheen -> vignette). */
static bool rf_rest_blit(render_ctx_t *ctx, Texture2D tex, Rectangle src, bool flip_x,
                         bool flip_y, Rectangle dest, Vector2 origin, float rotation,
                         Color tint)
{
    struct render_fast *fast = ctx->fast;
    const int source_x = (int)src.x, source_y = (int)src.y;
    const rf_frame_t *fr = rf_lookup(fast, tex.id, source_x, source_y);
    if (!fr || (int)src.width != (int)fr->w || (int)src.height != (int)fr->h ||
        !fast->rest_pass) {
        fast->stats.fallback++;
        fast->stats.draws++;
        return true;
    }
    const rf_atlas_t *atlas = &fast->atlases[fr->atlas];
    if (!atlas->valid) return true;
    fast->stats.draws++;
    if (!tint.a || !src.width || !src.height || !dest.width || !dest.height) return true;
    const unsigned tr = tint.r, tg = tint.g, tb = tint.b, ta = tint.a;
    const bool white = tr == 255U && tg == 255U && tb == 255U;
    const bool frame_opaque = fr->opaque != 0;
    const float sw = src.width, sh = src.height;
    const float adw = fabsf(dest.width), adh = fabsf(dest.height);
    const int dw = (int)adw, dh = (int)adh;
    const float rad = (fabsf(rotation) >= 360.0f ? fmodf(rotation, 360.0f) : rotation) *
                      0.01745329252f;
    const float cs = cosf(rad), sn = sinf(rad);
    const bool identity = fabsf(rotation) < 0.001f;
    const int tw = fast->tw, th = fast->th;
    const int atlas_w = atlas->width, atlas_h = atlas->height;
    const uint16_t *atlas_rgb = atlas->rgb;
    const uint8_t *atlas_alpha = atlas->alpha;

    int x0, y0, x1, y1;
    if (identity) {
        x0 = (int)(dest.x - origin.x);
        y0 = (int)(dest.y - origin.y);
        x1 = x0 + dw;
        y1 = y0 + dh;
    } else {
        float minx = INFINITY, miny = INFINITY, maxx = -INFINITY, maxy = -INFINITY;
        for (int i = 0; i < 4; ++i) {
            float lx = ((i & 1) ? fabsf(dest.width) : 0.0f) - origin.x;
            float ly = ((i & 2) ? fabsf(dest.height) : 0.0f) - origin.y;
            float x = dest.x + lx * cs - ly * sn;
            float y = dest.y + lx * sn + ly * cs;
            if (x < minx) minx = x;
            if (x > maxx) maxx = x;
            if (y < miny) miny = y;
            if (y > maxy) maxy = y;
        }
        x0 = (int)ceilf(minx - 0.5f);
        y0 = (int)ceilf(miny - 0.5f);
        x1 = (int)ceilf(maxx - 0.5f);
        y1 = (int)ceilf(maxy - 0.5f);
    }
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > tw) x1 = tw;
    if (y1 > th) y1 = th;
    if (x0 >= x1 || y0 >= y1) return true;

    uint32_t scanned = 0, blended = 0;
    rf_sheen_match_t match_scratch;
    const rf_sheen_match_t *match = NULL;
    if (!identity && !flip_x && !flip_y && white) {
        match = rf_sheen_lookup(fast, fr, source_x, source_y, (int)src.width,
                                (int)src.height, adw, adh, rotation, origin.x, origin.y,
                                dest.x, dest.y, &match_scratch);
    }
    if (match) {
        const rf_sheen_table_t *t = match->table;
        if (fast->rest_sheen_pending_count < RF_REST_MAX_SHEEN_PENDING) {
            const int ti = (int)(t - fast->sheen_tables);
            rf_sheen_pending_t *p =
                &fast->rest_sheen_pending[fast->rest_sheen_pending_count++];
            p->table = (ti >= 0 && ti < RF_SHEEN_TABLE_COUNT) ? ti : -1;
            p->shift_x = match->shift_x;
            p->shift_y = match->shift_y;
            p->ta = ta;
            if (p->table >= 0) {
                fast->stats.scanned_px += t->pix_count;
                return true;
            }
            fast->rest_sheen_pending_count--;
        }
        /* Queue full: fall through to the per-pixel path. */
    }
    if (identity) {
        const int left = (int)(dest.x - origin.x);
        const int top = (int)(dest.y - origin.y);
        const int isw = (int)sw, ish = (int)sh;
        const int count = x1 - x0;
        rf_sample_step_t xstep = rf_sample_step(x0 - left, isw, dw);
        for (int i = 0; i < count; ++i) {
            int sx = rf_sample_next(&xstep);
            if (flip_x) sx = isw - 1 - sx;
            sx += source_x;
            fast->xmap[i] = ((unsigned)sx < (unsigned)atlas_w) ? (int16_t)sx : (int16_t)-1;
        }
        rf_sample_step_t ystep = rf_sample_step(y0 - top, ish, dh);
        for (int y = y0; y < y1; ++y) {
            int sy = rf_sample_next(&ystep);
            if (flip_y) sy = ish - 1 - sy;
            sy += source_y;
            if ((unsigned)sy >= (unsigned)atlas_h) continue;
            const uint16_t *rgb = atlas_rgb + (size_t)sy * (size_t)atlas_w;
            const uint8_t *alpha =
                atlas_alpha ? atlas_alpha + (size_t)sy * (size_t)atlas_w : NULL;
            for (int i = 0; i < count; ++i) {
                ++scanned;
                int sx = fast->xmap[i];
                if (sx < 0) continue;
                unsigned raw_a = frame_opaque ? 255U : (alpha ? alpha[sx] : 255U);
                if (!raw_a) continue;
                rf_rest_apply_sheen(fast, x0 + i, y, rgb[sx], raw_a, tr, tg, tb, ta, white);
                ++blended;
            }
        }
    } else {
        for (int y = y0; y < y1; ++y) {
            const float dy = (float)y + 0.5f - dest.y;
            const float lx_const = dy * sn + origin.x;
            const float ly_const = dy * cs + origin.y;
            float tlo = -1e30f, thi = 1e30f;
            bool span_ok = true;
            if (cs > 1e-7f) {
                float l = (0.0f - lx_const) / cs;
                float h = (adw - lx_const) / cs;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (cs < -1e-7f) {
                float l = (adw - lx_const) / cs;
                float h = (0.0f - lx_const) / cs;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (!(lx_const >= 0.0f && lx_const < adw)) {
                span_ok = false;
            }
            if (span_ok) {
                const float ay = -sn;
                if (ay > 1e-7f) {
                    float l = (0.0f - ly_const) / ay;
                    float h = (adh - ly_const) / ay;
                    if (l > tlo) tlo = l;
                    if (h < thi) thi = h;
                } else if (ay < -1e-7f) {
                    float l = (adh - ly_const) / ay;
                    float h = (0.0f - ly_const) / ay;
                    if (l > tlo) tlo = l;
                    if (h < thi) thi = h;
                } else if (!(ly_const >= 0.0f && ly_const < adh)) {
                    span_ok = false;
                }
            }
            if (!span_ok || tlo >= thi) continue;
            int xa = (int)floorf(tlo + dest.x - 0.5f) - 1;
            int xb = (int)ceilf(thi + dest.x - 0.5f) + 1;
            if (xa < x0) xa = x0;
            if (xb > x1) xb = x1;
            if (xa >= xb) continue;
            for (int x = xa; x < xb; ++x) {
                ++scanned;
                const float dx = (float)x + 0.5f - dest.x;
                const float lx = dx * cs + dy * sn + origin.x;
                const float ly = -dx * sn + dy * cs + origin.y;
                if (lx < 0.0f || ly < 0.0f || lx >= adw || ly >= adh) continue;
                int sx = (int)((lx * sw) / adw);
                int sy = (int)((ly * sh) / adh);
                if (flip_x) sx = (int)sw - 1 - sx;
                if (flip_y) sy = (int)sh - 1 - sy;
                sx += source_x;
                sy += source_y;
                if ((unsigned)sx >= (unsigned)atlas_w || (unsigned)sy >= (unsigned)atlas_h) {
                    continue;
                }
                size_t idx = (size_t)sy * (size_t)atlas_w + (size_t)sx;
                unsigned raw_a = frame_opaque ? 255U : (atlas_alpha ? atlas_alpha[idx] : 255U);
                if (!raw_a) continue;
                rf_rest_apply_sheen(fast, x, y, atlas_rgb[idx], raw_a, tr, tg, tb, ta, white);
                ++blended;
            }
        }
    }
    fast->stats.scanned_px += scanned;
    fast->stats.blend_px += blended;
    return true;
}

/* ---------------- blit ---------------- */

static inline void rf_record_petal_layer(struct render_fast *fast, int x, int y,
                                         uint16_t src, unsigned raw_a, unsigned tr,
                                         unsigned tg, unsigned tb, unsigned ta, bool white)
{
    if (!fast->layer_rec_active || !fast->layer_rec_slot || !fast->layer_records) return;
    if ((unsigned)x >= (unsigned)APP_RENDER_W || (unsigned)y >= (unsigned)APP_RENDER_H) return;
    uint16_t slot = fast->layer_rec_slot[(size_t)y * APP_RENDER_W + x];
    if (slot == 0xFFFFu) return;
    if (fast->layer_record_count >= fast->layer_record_cap) {
        fast->layer_rec_overflow = true;
        return;
    }
    uint32_t n = fast->layer_record_count++;
    rf_layer_tmp_t *r = &fast->layer_records[n];
    r->src = src;
    r->raw_a = (uint8_t)raw_a;
    r->tr = (uint8_t)tr;
    r->tg = (uint8_t)tg;
    r->tb = (uint8_t)tb;
    r->ta = (uint8_t)ta;
    r->flags = white ? 1u : 0u;
    r->slot = slot;
    r->next = -1;
    int32_t tail = fast->layer_tail[slot];
    if (tail >= 0) fast->layer_records[tail].next = (int32_t)n;
    else fast->layer_head[slot] = (int32_t)n;
    fast->layer_tail[slot] = (int32_t)n;
}

static bool rf_sway_capture_petal(struct render_fast *fast, Texture2D tex,
                                  Rectangle src, bool flip_x, bool flip_y,
                                  Rectangle dest, Vector2 origin, float rotation,
                                  Color tint);

bool render_fast_blit(render_ctx_t *ctx, Texture2D tex, Rectangle src, bool flip_x,
                      bool flip_y, Rectangle dest, Vector2 origin, float rotation,
                      Color tint)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode) return false;
    if (fast->suppress) return true;
    if (fast->rest_pass) {
        const uint64_t t0 = rf_now_us();
        const bool ok = rf_rest_blit(ctx, tex, src, flip_x, flip_y, dest, origin, rotation,
                                     tint);
        fast->stats.sheen_us += rf_since_us(t0);
        return ok;
    }
    if (!tint.a || !src.width || !src.height || !dest.width || !dest.height) return true;
    if ((int)src.width <= 0 || (int)src.height <= 0) return true;

    const int source_x = (int)src.x;
    const int source_y = (int)src.y;
    const rf_frame_t *fr = rf_lookup(fast, tex.id, source_x, source_y);
    if (!fr || (int)src.width != (int)fr->w || (int)src.height != (int)fr->h) {
        fast->stats.fallback++;
        fast->stats.draws++;
        return false;
    }
    const rf_atlas_t *atlas = &fast->atlases[fr->atlas];
    if (!atlas->valid) {
        fast->stats.fallback++;
        fast->stats.draws++;
        return false;
    }
    if (fast->sway_petal_capture) {
        (void)rf_sway_capture_petal(fast, tex, src, flip_x, flip_y, dest, origin,
                                    rotation, tint);
        return true;
    }
    fast->stats.draws++;

    const unsigned tr = tint.r, tg = tint.g, tb = tint.b, ta = tint.a;
    const bool white = tr == 255U && tg == 255U && tb == 255U;
    const bool frame_opaque = fr->opaque != 0;
    const float sw = src.width, sh = src.height; /* positive */
    const float adw = fabsf(dest.width), adh = fabsf(dest.height);
    const int dw = (int)adw, dh = (int)adh;
    const float rad = (fabsf(rotation) >= 360.0f ? fmodf(rotation, 360.0f) : rotation) *
                      0.01745329252f;
    const float cs = cosf(rad), sn = sinf(rad);
    const bool identity = fabsf(rotation) < 0.001f;
    const int tw = fast->tw, th = fast->th;
    const int atlas_w = atlas->width, atlas_h = atlas->height;
    const uint16_t *atlas_rgb = atlas->rgb;
    const uint8_t *atlas_alpha = atlas->alpha;
    uint16_t *target = fast->target;
    const size_t stride = fast->stride;
    const bool rec_layers = fast->layer_rec_active && fr->atlas == 0;

    int x0, y0, x1, y1;
    if (identity) {
        x0 = (int)(dest.x - origin.x);
        y0 = (int)(dest.y - origin.y);
        x1 = x0 + dw;
        y1 = y0 + dh;
    } else {
        float minx = INFINITY, miny = INFINITY, maxx = -INFINITY, maxy = -INFINITY;
        for (int i = 0; i < 4; ++i) {
            float lx = ((i & 1) ? fabsf(dest.width) : 0.0f) - origin.x;
            float ly = ((i & 2) ? fabsf(dest.height) : 0.0f) - origin.y;
            float x = dest.x + lx * cs - ly * sn;
            float y = dest.y + lx * sn + ly * cs;
            if (x < minx) minx = x;
            if (x > maxx) maxx = x;
            if (y < miny) miny = y;
            if (y > maxy) maxy = y;
        }
        x0 = (int)ceilf(minx - 0.5f);
        y0 = (int)ceilf(miny - 0.5f);
        x1 = (int)ceilf(maxx - 0.5f);
        y1 = (int)ceilf(maxy - 0.5f);
    }
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > tw) x1 = tw;
    if (y1 > th) y1 = th;
    if (x0 >= x1 || y0 >= y1) return true;
    const bool fullscreen = (x0 == 0 && y0 == 0 && x1 == tw && y1 == th);

    uint32_t scanned = 0, opaque_written = 0, blended = 0;

    if (identity) {
        const int left = (int)(dest.x - origin.x);
        const int top = (int)(dest.y - origin.y);
        const int isw = (int)sw, ish = (int)sh;
        const bool unit_scale = !flip_x && !flip_y && isw == dw && ish == dh;
        if (fullscreen && white && !flip_x && !flip_y && left == 0 && top == 0 &&
            !frame_opaque) {
            rf_state_map_t *map = NULL;
            const int16_t *xmap = NULL, *ymap = NULL;
            bool half = false;
            int stat_kind = 0;
            if (isw == 240 && ish == 240 && dw == 480 && dh == 480) {
                if (source_x == fast->soft_x && source_y == fast->soft_y &&
                    fast->soft_map.valid && fast->soft_w == 240 && fast->soft_h == 240) {
                    map = &fast->soft_map;
                    half = true;
                } else if (source_x == fast->scrim_x && source_y == fast->scrim_y &&
                           fast->scrim_map.valid && fast->scrim_w == 240 &&
                           fast->scrim_h == 240) {
                    map = &fast->scrim_map;
                    half = true;
                    stat_kind = 2;
                } else if (source_x == fast->vig_x && source_y == fast->vig_y &&
                           fast->vig_map.valid && fast->vig_w == 240 && fast->vig_h == 240) {
                    map = &fast->vig_map;
                    half = true;
                    stat_kind = 1;
                } else if (source_x == fast->ambient_x && source_y == fast->ambient_y &&
                           fast->ambient_map.valid && fast->ambient_w == 240 &&
                           fast->ambient_h == 240) {
                    map = &fast->ambient_map;
                    half = true;
                }
            } else if (isw == 480 && ish == 480 && dw == 480 && dh == 480 &&
                       source_x == fast->glint_x && source_y == fast->glint_y &&
                       fast->glint_map.valid && fast->glint_w == 480 && fast->glint_h == 480) {
                map = &fast->glint_map;
                stat_kind = 3;
            }
            if (map) {
                const uint64_t tl0 = rf_now_us();
                const uint32_t bl = rf_state_scan_fullscreen(map, target, stride, x0, y0,
                                                             x1, y1, half, xmap, ymap, ta);
                scanned += (uint32_t)((y1 - y0) * (x1 - x0));
                blended += bl;
                fast->stats.scanned_px += scanned;
                fast->stats.blend_px += blended;
                if (fullscreen) {
                    fast->stats.fullscreen_ops++;
                    fast->stats.fullscreen_px += blended;
                }
                const uint32_t dt = rf_since_us(tl0);
                if (stat_kind == 1) fast->stats.vig_us += dt;
                else if (stat_kind == 2) fast->stats.scrim_us += dt;
                else if (stat_kind == 3) fast->stats.overlay_us += dt;
                return true;
            }
        }
        const int count = x1 - x0;
        const int first_lx = x0 - left;
        rf_sample_step_t xstep = rf_sample_step(first_lx, isw, dw);
        for (int i = 0; i < count; ++i) {
            int sx = rf_sample_next(&xstep);
            if (flip_x) sx = isw - 1 - sx;
            sx += source_x;
            fast->xmap[i] = ((unsigned)sx < (unsigned)atlas_w) ? (int16_t)sx : (int16_t)-1;
        }
        rf_sample_step_t ystep = rf_sample_step(y0 - top, ish, dh);
        for (int y = y0; y < y1; ++y) {
            int sy = rf_sample_next(&ystep);
            if (flip_y) sy = ish - 1 - sy;
            sy += source_y;
            if ((unsigned)sy >= (unsigned)atlas_h) continue;
            scanned += (uint32_t)count;
            uint16_t *dst = target + (size_t)y * stride + x0;
            const uint16_t *rgb = atlas_rgb + (size_t)sy * (size_t)atlas_w;
            const uint8_t *alpha = atlas_alpha ? atlas_alpha + (size_t)sy * (size_t)atlas_w : NULL;
            if (frame_opaque && ta == 255U && white && unit_scale) {
                int first = fast->xmap[0], last = fast->xmap[count - 1];
                bool contiguous = first >= 0 && last == first + count - 1 &&
                                  (unsigned)last < (unsigned)atlas_w;
                if (contiguous) {
                    raylib_lite_rgb565_copy(dst, rgb + first, (size_t)count);
                    opaque_written += (uint32_t)count;
                    continue;
                }
            }
            if (frame_opaque) {
                if (ta == 255U) {
                    if (white) {
                        for (int i = 0; i < count; ++i) {
                            int sx = fast->xmap[i];
                            if (sx >= 0) {
                                dst[i] = rgb[sx];
                                ++opaque_written;
                            }
                        }
                    } else {
                        for (int i = 0; i < count; ++i) {
                            int sx = fast->xmap[i];
                            if (sx >= 0) {
                                dst[i] = rf_tint565(rgb[sx], tr, tg, tb);
                                ++opaque_written;
                            }
                        }
                    }
                } else {
                    for (int i = 0; i < count; ++i) {
                        int sx = fast->xmap[i];
                        if (sx >= 0) {
                            dst[i] = rf_texture_blend(dst[i], rgb[sx], 255U, tr, tg, tb, ta, white);
                            ++blended;
                        }
                    }
                }
                continue;
            }
            for (int i = 0; i < count; ++i) {
                int sx = fast->xmap[i];
                if (sx < 0) continue;
                unsigned raw_a = alpha ? alpha[sx] : 255U;
                if (!raw_a) continue;
                uint16_t srcp = rgb[sx];
                if (rec_layers) {
                    rf_record_petal_layer(fast, x0 + i, y, srcp, raw_a, tr, tg, tb, ta, white);
                }
                if (raw_a == 255U && ta == 255U) {
                    dst[i] = rf_tint565(srcp, tr, tg, tb);
                    ++opaque_written;
                } else {
                    dst[i] = rf_texture_blend(dst[i], srcp, raw_a, tr, tg, tb, ta, white);
                    ++blended;
                }
            }
        }
    } else {
        for (int y = y0; y < y1; ++y) {
            const float dy = (float)y + 0.5f - dest.y;
            const float lx_const = dy * sn + origin.x;
            const float ly_const = dy * cs + origin.y;
            float tlo = -1e30f, thi = 1e30f;
            bool span_ok = true;
            /* lx = cs*dx + lx_const in [0, adw) */
            if (cs > 1e-7f) {
                float l = (0.0f - lx_const) / cs;
                float h = (adw - lx_const) / cs;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (cs < -1e-7f) {
                float l = (adw - lx_const) / cs;
                float h = (0.0f - lx_const) / cs;
                if (l > tlo) tlo = l;
                if (h < thi) thi = h;
            } else if (!(lx_const >= 0.0f && lx_const < adw)) {
                span_ok = false;
            }
            /* ly = -sn*dx + ly_const in [0, adh) */
            if (span_ok) {
                const float ay = -sn;
                if (ay > 1e-7f) {
                    float l = (0.0f - ly_const) / ay;
                    float h = (adh - ly_const) / ay;
                    if (l > tlo) tlo = l;
                    if (h < thi) thi = h;
                } else if (ay < -1e-7f) {
                    float l = (adh - ly_const) / ay;
                    float h = (0.0f - ly_const) / ay;
                    if (l > tlo) tlo = l;
                    if (h < thi) thi = h;
                } else if (!(ly_const >= 0.0f && ly_const < adh)) {
                    span_ok = false;
                }
            }
            if (!span_ok || tlo >= thi) continue;
            int xa = (int)floorf(tlo + dest.x - 0.5f) - 1;
            int xb = (int)ceilf(thi + dest.x - 0.5f) + 1;
            if (xa < x0) xa = x0;
            if (xb > x1) xb = x1;
            if (xa >= xb) continue;
            uint16_t *dst = target + (size_t)y * stride;
            for (int x = xa; x < xb; ++x) {
                ++scanned;
                const float dx = (float)x + 0.5f - dest.x;
                const float lx = dx * cs + dy * sn + origin.x;
                const float ly = -dx * sn + dy * cs + origin.y;
                if (lx < 0.0f || ly < 0.0f || lx >= adw || ly >= adh) continue;
                int sx = (int)((lx * sw) / adw);
                int sy = (int)((ly * sh) / adh);
                if (flip_x) sx = (int)sw - 1 - sx;
                if (flip_y) sy = (int)sh - 1 - sy;
                sx += source_x;
                sy += source_y;
                if ((unsigned)sx >= (unsigned)atlas_w || (unsigned)sy >= (unsigned)atlas_h) continue;
                size_t idx = (size_t)sy * (size_t)atlas_w + (size_t)sx;
                unsigned raw_a = frame_opaque ? 255U : (atlas_alpha ? atlas_alpha[idx] : 255U);
                if (!raw_a) continue;
                uint16_t srcp = atlas_rgb[idx];
                if (rec_layers) {
                    rf_record_petal_layer(fast, x, y, srcp, raw_a, tr, tg, tb, ta, white);
                }
                if (raw_a == 255U && ta == 255U) {
                    dst[x] = rf_tint565(srcp, tr, tg, tb);
                    ++opaque_written;
                } else {
                    dst[x] = rf_texture_blend(dst[x], srcp, raw_a, tr, tg, tb, ta, white);
                    ++blended;
                }
            }
        }
    }

    fast->stats.scanned_px += scanned;
    fast->stats.opaque_px += opaque_written;
    fast->stats.blend_px += blended;
    if (fullscreen) {
        fast->stats.fullscreen_ops++;
        fast->stats.fullscreen_px += opaque_written + blended;
    }
    return true;
}

/* ---------------- exact solid rectangle fill (Engine primitive blend) ---------------- */

typedef struct {
    uint16_t pixel;
    unsigned alpha, inverse, red, green, blue, red_blue;
} rf_paint_t;

static inline uint16_t rf_prim_blend(uint32_t old, const rf_paint_t *p)
{
    uint32_t rb = (((old & 0xf800U) << 8) | ((old & 31U) << 3)) * p->inverse + p->red_blue;
    rb = (rb + 0x00010001U + ((rb >> 8) & 0x00ff00ffU)) >> 8;
    unsigned g = (((old >> 5) & 63U) << 2) * p->inverse + p->green;
    g = (g + 1U + (g >> 8)) >> 8;
    return (uint16_t)(((rb & 0x00f80000U) >> 8) | ((g & 0xfcU) << 3) | ((rb & 0xf8U) >> 3));
}

static void rf_paint_init(rf_paint_t *p, Color c)
{
    p->pixel = rf_rgb565(c);
    p->alpha = c.a;
    p->inverse = 255U - c.a;
    p->red = (unsigned)c.r * c.a;
    p->green = (unsigned)c.g * c.a;
    p->blue = (unsigned)c.b * c.a;
    p->red_blue = ((uint32_t)c.r * c.a << 16) | ((uint32_t)c.b * c.a);
}

bool render_fast_fill_rect(render_ctx_t *ctx, int x, int y, int w, int h, Color color)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode) return false;
    if (!color.a || w <= 0 || h <= 0) return true;
    fast->stats.draws++;
    int x0 = x < 0 ? 0 : x;
    int y0 = y < 0 ? 0 : y;
    int x1 = x + w > fast->tw ? fast->tw : x + w;
    int y1 = y + h > fast->th ? fast->th : y + h;
    if (x0 >= x1 || y0 >= y1) return true;
    const int count = x1 - x0;
    const uint32_t pixels = (uint32_t)count * (uint32_t)(y1 - y0);
    const bool fullscreen = (x0 == 0 && y0 == 0 && x1 == fast->tw && y1 == fast->th);
    rf_paint_t paint;
    rf_paint_init(&paint, color);
    const uint64_t fill_t0 = rf_now_us();
    uint16_t *target = fast->target;
    const size_t stride = fast->stride;
    if (color.a == 255) {
        for (int yy = y0; yy < y1; ++yy) {
            uint16_t *dst = target + (size_t)yy * stride + x0;
            if (count >= 32) {
                raylib_lite_rgb565_fill(dst, paint.pixel, (size_t)count);
            } else {
                for (int i = 0; i < count; ++i) dst[i] = paint.pixel;
            }
        }
        fast->stats.opaque_px += pixels;
    } else {
        uint16_t lr[32], lg[64], lb[32];
        for (unsigned i = 0; i < 32; ++i) {
            lr[i] = (uint16_t)(rf_prim_blend(i << 11, &paint) & 0xf800U);
            lb[i] = (uint16_t)(rf_prim_blend(i, &paint) & 0x001fU);
        }
        for (unsigned i = 0; i < 64; ++i) {
            lg[i] = (uint16_t)(rf_prim_blend(i << 5, &paint) & 0x07e0U);
        }
        const bool pair_ok = ((count & 1) == 0) && ((uintptr_t)(target + x0) & 3u) == 0u &&
                             (stride & 1u) == 0u;
        if (pair_ok) {
            for (int yy = y0; yy < y1; ++yy) {
                uint16_t *dst = target + (size_t)yy * stride + x0;
                for (int i = 0; i < count; i += 2) {
                    uint32_t d;
                    memcpy(&d, dst + i, sizeof(d));
                    const uint16_t old0 = (uint16_t)d;
                    const uint16_t old1 = (uint16_t)(d >> 16);
                    const uint16_t o0 = (uint16_t)(lr[old0 >> 11] |
                        lg[(old0 >> 5) & 63U] | lb[old0 & 31U]);
                    const uint16_t o1 = (uint16_t)(lr[old1 >> 11] |
                        lg[(old1 >> 5) & 63U] | lb[old1 & 31U]);
                    const uint32_t o = (uint32_t)o0 | ((uint32_t)o1 << 16);
                    memcpy(dst + i, &o, sizeof(o));
                }
            }
        } else {
            for (int yy = y0; yy < y1; ++yy) {
                uint16_t *dst = target + (size_t)yy * stride + x0;
                for (int i = 0; i < count; ++i) {
                    uint16_t old = dst[i];
                    dst[i] = (uint16_t)(lr[old >> 11] | lg[(old >> 5) & 63U] |
                                        lb[old & 31U]);
                }
            }
        }
        fast->stats.blend_px += pixels;
    }
    if (fullscreen) {
        fast->stats.fullscreen_ops++;
        fast->stats.fullscreen_px += pixels;
    }
    if (fullscreen && color.a != 255 && !color.r && !color.g && !color.b) {
        fast->stats.dark_us += rf_since_us(fill_t0);
    }
    return true;
}

/* ---------------- exact Engine primitive rasterizers ---------------- */

typedef struct {
    struct render_fast *fast;
    uint16_t *target;
    size_t stride;
    int width, height;
} rf_surface_t;

static void rf_prim_span(rf_surface_t *s, int y, int x0, int x1,
                         const rf_paint_t *paint)
{
    if (!paint->alpha || y < 0 || y >= s->height) return;
    if (x0 < 0) x0 = 0;
    if (x1 > s->width) x1 = s->width;
    if (x0 >= x1) return;
    const int count = x1 - x0;
    uint16_t *dst = s->target + (size_t)y * s->stride + x0;
    if (s->fast->probe_mask) {
        uint8_t bit = s->fast->prim_back ? 1u : 2u;
        uint8_t *m = s->fast->probe_mask + (size_t)y * APP_RENDER_W + x0;
        for (int i = 0; i < count; ++i) m[i] |= bit;
    }
    if (paint->alpha == 255) {
        if (count >= 32) raylib_lite_rgb565_fill(dst, paint->pixel, (size_t)count);
        else for (int i = 0; i < count; ++i) dst[i] = paint->pixel;
        s->fast->stats.opaque_px += (uint32_t)count;
    } else {
        if (count >= 32) {
            uint16_t lr[32], lg[64], lb[32];
            for (unsigned i = 0; i < 32; ++i) {
                lr[i] = (uint16_t)(rf_prim_blend(i << 11, paint) & 0xf800U);
                lb[i] = (uint16_t)(rf_prim_blend(i, paint) & 0x001fU);
            }
            for (unsigned i = 0; i < 64; ++i) {
                lg[i] = (uint16_t)(rf_prim_blend(i << 5, paint) & 0x07e0U);
            }
            for (int i = 0; i < count; ++i) {
                uint16_t old = dst[i];
                dst[i] = (uint16_t)(lr[old >> 11] | lg[(old >> 5) & 63U] | lb[old & 31U]);
            }
        } else {
            for (int i = 0; i < count; ++i) dst[i] = rf_prim_blend(dst[i], paint);
        }
        s->fast->stats.blend_px += (uint32_t)count;
    }
}

/* put_pixel() in the Engine facade uses /255 (not the primitive_blend lane
 * formula); lines and ellipse outlines go through it. */
static inline uint16_t rf_put_pixel_blend(uint16_t old, Color c)
{
    unsigned a = c.a, ia = 255U - a;
    unsigned r = ((((old >> 11) & 31U) << 3) * ia + (unsigned)c.r * a) / 255U;
    unsigned g = ((((old >> 5) & 63U) << 2) * ia + (unsigned)c.g * a) / 255U;
    unsigned b = (((old & 31U) << 3) * ia + (unsigned)c.b * a) / 255U;
    return (uint16_t)(((r & 0xf8U) << 8) | ((g & 0xfcU) << 3) | (b >> 3));
}

static void rf_prim_put(rf_surface_t *s, int x, int y, Color c)
{
    if ((unsigned)x >= (unsigned)s->width || (unsigned)y >= (unsigned)s->height) return;
    if (!c.a) return;
    uint16_t *dst = s->target + (size_t)y * s->stride + x;
    if (s->fast->probe_mask) {
        s->fast->probe_mask[(size_t)y * APP_RENDER_W + x] |= s->fast->prim_back ? 1u : 2u;
    }
    if (c.a == 255) {
        *dst = rf_rgb565(c);
        s->fast->stats.opaque_px++;
    } else {
        *dst = rf_put_pixel_blend(*dst, c);
        s->fast->stats.blend_px++;
    }
}

static inline int64_t rf_edge(int ax, int ay, int bx, int by, int px, int py)
{
    return ((int64_t)px - ax) * ((int64_t)by - ay) -
           ((int64_t)py - ay) * ((int64_t)bx - ax);
}

static inline int64_t rf_tri_floor_div(int64_t n, int64_t d)
{
    return n / d - (n % d < 0);
}

static inline int64_t rf_tri_ceil_div(int64_t n, int64_t d)
{
    return n / d + (n % d > 0);
}

static void rf_prim_triangle(rf_surface_t *s, int ax, int ay, int bx, int by, int cx, int cy,
                             Color color)
{
    if (!color.a) return;
    int minx = ax < bx ? (ax < cx ? ax : cx) : (bx < cx ? bx : cx);
    int maxx = ax > bx ? (ax > cx ? ax : cx) : (bx > cx ? bx : cx);
    int miny = ay < by ? (ay < cy ? ay : cy) : (by < cy ? by : cy);
    int maxy = ay > by ? (ay > cy ? ay : cy) : (by > cy ? by : cy);
    if (minx < 0) minx = 0;
    if (miny < 0) miny = 0;
    if (maxx >= s->width) maxx = s->width - 1;
    if (maxy >= s->height) maxy = s->height - 1;
    int64_t area = rf_edge(ax, ay, bx, by, cx, cy);
    if (!area || minx > maxx || miny > maxy) return;
    rf_paint_t paint;
    rf_paint_init(&paint, color);
    int winding = area > 0 ? 1 : -1;
    int vx[3] = {ax, bx, cx}, vy[3] = {ay, by, cy};
    int64_t slope[3], value[3], step[3];
    for (int i = 0; i < 3; ++i) {
        int j = (i + 1) % 3;
        slope[i] = ((int64_t)vy[j] - vy[i]) * winding;
        step[i] = -((int64_t)vx[j] - vx[i]) * winding;
        value[i] = rf_edge(vx[i], vy[i], vx[j], vy[j], 0, miny) * winding;
        if (!(slope[i] > 0 || (slope[i] == 0 && step[i] > 0))) value[i] -= 1;
    }
    for (int y = miny; y <= maxy; ++y) {
        int64_t first = minx, last = maxx;
        bool inside = true;
        for (int i = 0; i < 3; ++i) {
            if (slope[i] > 0) {
                int64_t lo = rf_tri_ceil_div(-value[i], slope[i]);
                if (lo > first) first = lo;
            } else if (slope[i] < 0) {
                int64_t hi = rf_tri_floor_div(value[i], -slope[i]);
                if (hi < last) last = hi;
            } else if (value[i] < 0) {
                inside = false;
            }
            value[i] += step[i];
        }
        if (inside && first <= last) rf_prim_span(s, y, (int)first, (int)last + 1, &paint);
    }
}

static void rf_prim_ellipse(rf_surface_t *s, int cx, int cy, float rh, float rv, Color color,
                            bool outline)
{
    rh = fabsf(rh);
    rv = fabsf(rv);
    if (rh < .5f || rv < .5f) return;
    int hy = (int)ceilf(rv);
    rf_paint_t paint;
    rf_paint_init(&paint, color);
    for (int y = -hy; y <= hy; ++y) {
        float ny = (y + .5f) / rv, remain = 1 - ny * ny;
        if (remain < 0) continue;
        int span = (int)floorf(rh * sqrtf(remain));
        if (outline) {
            rf_prim_put(s, cx - span, cy + y, color);
            rf_prim_put(s, cx + span, cy + y, color);
        } else {
            rf_prim_span(s, cy + y, cx - span, cx + span + 1, &paint);
        }
    }
}

static void rf_prim_line(rf_surface_t *s, int x0, int y0, int x1, int y1, Color color)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1, dy = -abs(y1 - y0),
        sy = y0 < y1 ? 1 : -1;
    int error = dx + dy;
    for (;;) {
        rf_prim_put(s, x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int twice = 2 * error;
        if (twice >= dy) {
            error += dy;
            x0 += sx;
        }
        if (twice <= dx) {
            error += dx;
            y0 += sy;
        }
    }
}

static bool rf_primitive_begin(render_ctx_t *ctx, rf_surface_t *s, bool count_draw)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode) return false;
    s->fast = fast;
    s->target = fast->target;
    s->stride = fast->stride;
    s->width = fast->tw;
    s->height = fast->th;
    if (count_draw) fast->stats.draws++;
    return true;
}

bool render_fast_triangle(render_ctx_t *ctx, int ax, int ay, int bx, int by, int cx, int cy,
                          Color color)
{
    rf_surface_t s;
    if (!rf_primitive_begin(ctx, &s, true)) return false;
    rf_prim_triangle(&s, ax, ay, bx, by, cx, cy, color);
    return true;
}

bool render_fast_ellipse(render_ctx_t *ctx, int cx, int cy, float rx, float ry, Color color,
                         bool outline)
{
    rf_surface_t s;
    if (!rf_primitive_begin(ctx, &s, true)) return false;
    rf_prim_ellipse(&s, cx, cy, rx, ry, color, outline);
    return true;
}

bool render_fast_line(render_ctx_t *ctx, int x0, int y0, int x1, int y1, Color color)
{
    rf_surface_t s;
    if (!rf_primitive_begin(ctx, &s, true)) return false;
    rf_prim_line(&s, x0, y0, x1, y1, color);
    return true;
}

void render_fast_clear(render_ctx_t *ctx, Color color)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode) {
        raylib_lite_raylib_clear_background(color);
        return;
    }
    const uint64_t t0 = rf_now_us();
    uint16_t px = rf_rgb565(color);
    if (fast->stride == (size_t)fast->tw) {
        raylib_lite_rgb565_fill(fast->target, px, (size_t)fast->tw * (size_t)fast->th);
    } else {
        for (int y = 0; y < fast->th; ++y) {
            raylib_lite_rgb565_fill(fast->target + (size_t)y * fast->stride, px, (size_t)fast->tw);
        }
    }
    fast->stats.clear_us += rf_since_us(t0);
    uint32_t pixels = (uint32_t)fast->tw * (uint32_t)fast->th;
    fast->stats.fullscreen_ops++;
    fast->stats.fullscreen_px += pixels;
    fast->stats.opaque_px += pixels;
}

void render_fast_note_fallback(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active) return;
    fast->stats.fallback++;
    fast->stats.draws++;
}

bool render_fast_bake_active(const render_ctx_t *ctx)
{
    return ctx && ctx->fast && ctx->fast->active && ctx->fast->bake;
}

void render_fast_get_stats(const render_ctx_t *ctx, render_fast_stats_t *out)
{
    if (!out) return;
    if (!ctx || !ctx->fast) {
        memset(out, 0, sizeof(*out));
        return;
    }
    *out = ctx->fast->stats;
}

void render_fast_begin_frame(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return;
    memset(&fast->stats, 0, sizeof(fast->stats));
    fast->rest_pass = false;
    fast->prim_back = false;
    fast->sway_sheen_capture = false;
    fast->sway_capture_failed = false;
    fast->sway_petal_capture = false;
    fast->sway_petal_failed = false;
    fast->sway_petal_pending_count = 0;
    fast->rest_sheen_pending_count = 0;
    fast->rest_tick_active = NULL;
    fast->suppress = false;
    fast->bake = false;
    fast->table_light_pending = false;
    int w = 0, h = 0;
    size_t stride = 0;
    uint16_t *fb = raylib_lite_raylib_get_framebuffer(&w, &h, &stride);
    if (!fb || w <= 0 || h <= 0 || stride == 0) {
        fast->active = false;
        return;
    }
    fast->target = fb;
    fast->stride = stride;
    fast->tw = w;
    fast->th = h;
    fast->active = true;
}

bool render_fast_active(const render_ctx_t *ctx)
{
    return ctx && ctx->fast && ctx->fast->active && !ctx->coverage_mode;
}

bool render_fast_get_frame_target(render_ctx_t *ctx, uint16_t **pixels,
                                  size_t *stride_px)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || !fast->target || !pixels || !stride_px) return false;
    if (fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride < (size_t)APP_RENDER_W) {
        return false;
    }
    *pixels = fast->target;
    *stride_px = fast->stride;
    return true;
}

void render_fast_note_prerender(render_ctx_t *ctx)
{
    render_fast_note_prerender_ex(ctx, 0);
}

void render_fast_note_prerender_ex(render_ctx_t *ctx, uint32_t decode_us)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active) return;
    fast->stats.draws++;
    fast->stats.opaque_px += RF_PLATE_PIXELS;
    fast->stats.fullscreen_ops++;
    fast->stats.fullscreen_px += RF_PLATE_PIXELS;
    fast->stats.plates++;
    fast->stats.prerender++;
    fast->stats.decode_us += decode_us;
}

static inline uint8_t rf_a8(float alpha)
{
    if (!(alpha > 0.0f)) return 0;
    if (alpha >= 1.0f) return 255;
    return (uint8_t)(alpha * 255.0f + 0.5f);
}

static void rf_copy_plate_cpu(struct render_fast *fast, const uint16_t *plate)
{
    if (fast->stride == (size_t)fast->tw && fast->tw == APP_RENDER_W &&
        fast->th == APP_RENDER_H) {
        raylib_lite_rgb565_copy(fast->target, plate, (size_t)APP_RENDER_W * APP_RENDER_H);
    } else {
        for (int y = 0; y < fast->th && y < APP_RENDER_H; ++y) {
            int n = fast->tw < APP_RENDER_W ? fast->tw : APP_RENDER_W;
            raylib_lite_rgb565_copy(fast->target + (size_t)y * fast->stride,
                                    plate + (size_t)y * APP_RENDER_W, (size_t)n);
        }
    }
}

#if defined(ESP_PLATFORM)
static bool rf_ppa_ensure(struct render_fast *fast)
{
    if (!fast->ppa_tried) {
        fast->ppa_tried = true;
        ppa_client_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.oper_type = PPA_OPERATION_SRM;
        cfg.max_pending_trans_num = 1;
        cfg.data_burst_length = PPA_DATA_BURST_LENGTH_128;
        ppa_client_handle_t handle = NULL;
        if (ppa_register_client(&cfg, &handle) == ESP_OK && handle) {
            fast->ppa_srm = handle;
            fast->ppa_ready = true;
        }
    }
    return fast->ppa_ready && fast->ppa_srm;
}

static bool rf_ppa_cache_sync(const void *ptr, size_t bytes, int dir_flags)
{
    if (!ptr || !bytes) return false;
    const int flags = dir_flags | ESP_CACHE_MSYNC_FLAG_UNALIGNED;
    return esp_cache_msync((void *)ptr, bytes, flags) == ESP_OK;
}

/* Partially aligned PPA SRM plate copy into the framebuffer: align the DMA
 * output start to 64 B inside the first row (skipping head_px pixels), copy
 * the full remaining rows except the last row, and repair head columns and
 * the last row on the CPU. Cache coherency is explicit: write back the source
 * plate's dirty lines before DMA, invalidate stale target lines around DMA,
 * and write back the CPU-repaired lines afterwards. */
static bool rf_ppa_partial_copy_h(ppa_client_handle_t srm_h, uint16_t *tgt,
                                  const uint16_t *plate, int height)
{
    if (!srm_h || !tgt || !plate) return false;
    if (height < 2 || height > APP_RENDER_H) return false;
    if (!esp_ptr_external_ram(tgt) || !esp_ptr_external_ram(plate)) return false;
    if (((uintptr_t)plate & (RF_PLATE_ALIGN - 1u)) != 0u) return false;
    const uintptr_t addr = (uintptr_t)tgt;
    const uint32_t rem = (uint32_t)(addr & (RF_PLATE_ALIGN - 1u));
    if (rem == 0u || rem >= RF_PLATE_ALIGN) return false;
    if ((rem & 3u) != 0u || ((RF_PLATE_ALIGN - rem) & 3u) != 0u) return false;
    const uint32_t head_bytes = RF_PLATE_ALIGN - rem;
    const uint32_t head_px = head_bytes / 2u;
    if (head_px >= (uint32_t)APP_RENDER_W) return false;
    const uint32_t block_w = (uint32_t)APP_RENDER_W - head_px;
    const uint32_t block_h = (uint32_t)height - 1u;
    const uint32_t out_buf_size = (uint32_t)APP_RENDER_W * block_h * 2u;
    if ((out_buf_size & (RF_PLATE_ALIGN - 1u)) != 0u) return false;
    const size_t plate_bytes = (size_t)APP_RENDER_W * (size_t)height * sizeof(uint16_t);
    if (!rf_ppa_cache_sync(plate, plate_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M)) {
        return false;
    }
    if (!rf_ppa_cache_sync(tgt, plate_bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C)) {
        return false;
    }
    ppa_srm_oper_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.in.buffer = plate;
    cfg.in.pic_w = APP_RENDER_W;
    cfg.in.pic_h = (uint32_t)height;
    cfg.in.block_w = block_w;
    cfg.in.block_h = block_h;
    cfg.in.block_offset_x = head_px;
    cfg.in.block_offset_y = 0;
    cfg.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    cfg.out.buffer = (uint8_t *)tgt + head_bytes;
    cfg.out.buffer_size = out_buf_size;
    cfg.out.pic_w = APP_RENDER_W;
    cfg.out.pic_h = block_h;
    cfg.out.block_offset_x = 0;
    cfg.out.block_offset_y = 0;
    cfg.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    cfg.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
    cfg.scale_x = 1.0f;
    cfg.scale_y = 1.0f;
    cfg.rgb_swap = false;
    cfg.byte_swap = false;
    cfg.alpha_update_mode = PPA_ALPHA_NO_CHANGE;
    cfg.mode = PPA_TRANS_MODE_BLOCKING;
    if (ppa_do_scale_rotate_mirror(srm_h, &cfg) != ESP_OK) return false;
    if (!rf_ppa_cache_sync(tgt, plate_bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C)) {
        return false;
    }
    if (head_px) {
        const size_t hb = (size_t)head_bytes;
        for (uint32_t y = 0; y < block_h; ++y) {
            memcpy(tgt + (size_t)y * APP_RENDER_W,
                   plate + (size_t)y * APP_RENDER_W, hb);
        }
        memcpy(tgt + (size_t)(height - 1) * APP_RENDER_W,
               plate + (size_t)(height - 1) * APP_RENDER_W,
               (size_t)APP_RENDER_W * sizeof(uint16_t));
    }
    if (!rf_ppa_cache_sync(tgt, plate_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M)) {
        return false;
    }
    return true;
}

static bool rf_ppa_partial_copy(ppa_client_handle_t srm_h, uint16_t *tgt,
                                const uint16_t *plate)
{
    return rf_ppa_partial_copy_h(srm_h, tgt, plate, APP_RENDER_H);
}
#endif

static void rf_copy_plate_to_fb(struct render_fast *fast, const uint16_t *plate)
{
#if defined(ESP_PLATFORM)
    if (fast->ppa_partial_ok && fast->stride == (size_t)fast->tw &&
        fast->tw == APP_RENDER_W && fast->th == APP_RENDER_H &&
        fast->target && plate) {
        const uint32_t rem = (uint32_t)((uintptr_t)fast->target &
                                        (RF_PLATE_ALIGN - 1u));
        if (rem && rem < RF_PLATE_ALIGN && (rem & 3u) == 0u &&
            (fast->ppa_partial_rem_mask & (1u << (rem >> 2))) &&
            rf_ppa_ensure(fast) &&
            rf_ppa_partial_copy(fast->ppa_srm, fast->target, plate)) {
            return;
        }
    }
#endif
    rf_copy_plate_cpu(fast, plate);
}

#if defined(ESP_PLATFORM)
bool render_fast_ppa_partial_copy_probe(render_ctx_t *ctx, void *client,
                                        uint16_t *fb, const uint16_t *plate)
{
    (void)ctx;
    return rf_ppa_partial_copy((ppa_client_handle_t)client, fb, plate);
}

bool render_fast_ppa_partial_copy_probe_h(render_ctx_t *ctx, void *client,
                                          uint16_t *fb, const uint16_t *plate,
                                          int height)
{
    (void)ctx;
    return rf_ppa_partial_copy_h((ppa_client_handle_t)client, fb, plate, height);
}

void render_fast_ppa_partial_set(render_ctx_t *ctx, bool ok, uint32_t rem_mask)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return;
    fast->ppa_partial_ok = ok;
    fast->ppa_partial_rem_mask = ok ? rem_mask : 0u;
}
#endif

void render_fast_release_show_plate(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->show_plate) return;
    rf_psram_free(fast->show_plate);
    fast->show_plate = NULL;
}

bool render_fast_copy_show_plate(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode || !fast->show_plate) return false;
    const uint64_t t0 = rf_now_us();
    rf_copy_plate_to_fb(fast, fast->show_plate);
    fast->stats.copy_us += rf_since_us(t0);
    fast->table_light_pending = true;
    fast->stats.fullscreen_ops++;
    fast->stats.fullscreen_px += RF_PLATE_PIXELS;
    fast->stats.opaque_px += RF_PLATE_PIXELS;
    fast->stats.plates++;
    return true;
}

bool render_fast_take_table_light(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->table_light_pending) return false;
    fast->table_light_pending = false;
    return true;
}

int render_fast_rest_plate_index(const render_ctx_t *ctx, uint8_t ambient_a8)
{
    const struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || (!fast->rest_ready && !fast->sway_ready)) return -1;
    int level = (int)ambient_a8 - RF_REST_LEVEL_BASE;
    if (level < 0 || level >= RF_REST_LEVEL_COUNT) return -1;
    return level;
}

bool render_fast_sway_ready_available(const render_ctx_t *ctx)
{
    const struct render_fast *fast = ctx ? ctx->fast : NULL;
    return fast && fast->sway_ready && fast->sway_mid_cur && fast->sway_mid41_cur &&
           fast->sway_final_cur && fast->vig_map.valid;
}

static bool rf_sway_set_level(struct render_fast *fast, int target)
{
    if (!fast->sway_ready || target < 0 || target >= RF_REST_LEVEL_COUNT) return false;
    while (fast->sway_level < target) {
        const int l = ++fast->sway_level;
        const rf_delta_t *d = fast->sway_mid_deltas[l];
        uint32_t n = fast->sway_mid_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->sway_mid_cur[d[i].idx] = d[i].next;
        d = fast->sway_mid41_deltas[l];
        n = fast->sway_mid41_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->sway_mid41_cur[d[i].idx] = d[i].next;
        d = fast->sway_final_deltas[l];
        n = fast->sway_final_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->sway_final_cur[d[i].idx] = d[i].next;
    }
    while (fast->sway_level > target) {
        const int l = fast->sway_level--;
        const rf_delta_t *d = fast->sway_mid_deltas[l];
        uint32_t n = fast->sway_mid_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->sway_mid_cur[d[i].idx] = d[i].prev;
        d = fast->sway_mid41_deltas[l];
        n = fast->sway_mid41_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->sway_mid41_cur[d[i].idx] = d[i].prev;
        d = fast->sway_final_deltas[l];
        n = fast->sway_final_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->sway_final_cur[d[i].idx] = d[i].prev;
    }
    return true;
}

static bool rf_copy_sway_ready(render_ctx_t *ctx, uint8_t ambient_a8, int kind)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode || !fast->sway_ready ||
        fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W || !fast->sway_mid_cur ||
        !fast->sway_mid41_cur || !fast->sway_final_cur || !fast->vig_map.valid) {
        return false;
    }
    const int level = (int)ambient_a8 - RF_REST_LEVEL_BASE;
    if (level < 0 || level >= RF_REST_LEVEL_COUNT) return false;
    fast->rest_sheen_pending_count = 0;
    fast->rest_tick_active = NULL;
    uint64_t t0 = rf_now_us();
    if (!rf_sway_set_level(fast, level)) return false;
    fast->stats.level_us += rf_since_us(t0);
    const uint16_t *mid = kind == 2 ? fast->sway_mid41_cur : fast->sway_mid_cur;
    if (kind != 0) {
        /* Tap tail: defer the mid copy/sheen to the fused scrim flush. */
        fast->rest_pass = true;
        fast->plate_mode = RF_PLATE_SWAY_READY;
        fast->plate_mid_cur = mid;
        fast->tap_deferred = true;
        fast->tap_deferred_rest = false;
        fast->tap_deferred_glint_ta = 0;
        return true;
    }
    t0 = rf_now_us();
    const uint16_t *plate = fast->sway_final_cur;
    rf_copy_plate_to_fb(fast, plate);
    fast->stats.copy_us += rf_since_us(t0);
    fast->stats.fullscreen_ops++;
    fast->stats.fullscreen_px += RF_PLATE_PIXELS;
    fast->stats.opaque_px += RF_PLATE_PIXELS;
    fast->stats.plates++;
    fast->rest_pass = true;
    fast->plate_mode = RF_PLATE_SWAY_READY;
    fast->plate_mid_cur = mid;
    fast->tap_deferred = false;
    return true;
}

bool render_fast_copy_sway_ready_plate(render_ctx_t *ctx, uint8_t ambient_a8)
{
    /* Steady plate: final (vignette over glints31) with mid plate retained
     * for sheen pixel re-composition. */
    return rf_copy_sway_ready(ctx, ambient_a8, 0);
}

bool render_fast_copy_sway_ready_mid_plate(render_ctx_t *ctx, uint8_t ambient_a8)
{
    return rf_copy_sway_ready(ctx, ambient_a8, 1);
}

bool render_fast_copy_sway_ready_tap_plate(render_ctx_t *ctx, uint8_t ambient_a8)
{
    return rf_copy_sway_ready(ctx, ambient_a8, 2);
}

bool render_fast_post_sway_available(const render_ctx_t *ctx)
{
    const struct render_fast *fast = ctx ? ctx->fast : NULL;
    return fast && fast->post_ready && fast->post_mid26 && fast->post_final26 &&
           fast->post_mid31 && fast->post_mid41 && fast->vig_map.valid &&
           fast->glint_map.valid;
}

/* Copy one of the baked post-sway plates. Steady frames use the final plate
 * at glint alpha 26 (vignette applied) and re-compose sheen pixels from the
 * matching mid plate; tap tails use the pre-vignette mid plate for alpha
 * 26/31/41 so tap overlays and the deferred vignette stay exact. */
bool render_fast_copy_post_sway_plate(render_ctx_t *ctx, uint8_t glint_a8, bool mid_only)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode || !fast->post_ready ||
        fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W || !fast->post_mid26 ||
        !fast->post_final26 || !fast->post_mid31 || !fast->post_mid41 ||
        !fast->vig_map.valid) {
        return false;
    }
    const uint16_t *mid = NULL;
    const uint16_t *plate = NULL;
    if (mid_only) {
        if (glint_a8 == 26U) mid = fast->post_mid26;
        else if (glint_a8 == 31U) mid = fast->post_mid31;
        else if (glint_a8 == 41U) mid = fast->post_mid41;
        else return false;
        plate = mid;
    } else {
        if (glint_a8 != 26U) return false;
        mid = fast->post_mid26;
        plate = fast->post_final26;
    }
    fast->rest_sheen_pending_count = 0;
    fast->rest_tick_active = NULL;
    if (mid_only) {
        /* Tap tail: defer the mid copy/sheen to the fused scrim flush. */
        fast->rest_pass = true;
        fast->plate_mode = RF_PLATE_TAP_BASE;
        fast->plate_mid_cur = mid;
        fast->tap_deferred = true;
        fast->tap_deferred_rest = false;
        fast->tap_deferred_glint_ta = 0;
        return true;
    }
    uint64_t t0 = rf_now_us();
    rf_copy_plate_to_fb(fast, plate);
    fast->stats.copy_us += rf_since_us(t0);
    fast->stats.fullscreen_ops++;
    fast->stats.fullscreen_px += RF_PLATE_PIXELS;
    fast->stats.opaque_px += RF_PLATE_PIXELS;
    fast->stats.plates++;
    fast->rest_pass = true;
    fast->plate_mode = RF_PLATE_POST_SWAY;
    fast->plate_mid_cur = mid;
    fast->tap_deferred = false;
    return true;
}

/* Apply queued sheen spans to the already-copied mid plate without vignette,
 * then end the plate pass so subsequent tap overlays use normal fast paths. */
void render_fast_finish_sheen_plain(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->rest_pass) return;
    if (fast->tap_deferred) {
        fast->rest_tick_active = NULL;
        fast->rest_pass = false;
        fast->plate_mode = RF_PLATE_NONE;
        return;
    }
    const uint64_t t0 = rf_now_us();
    const int np = fast->rest_sheen_pending_count;
    uint16_t *target = fast->target;
    const uint16_t *mid = fast->plate_mid_cur;
    if (np > 0 && mid) {
        rf_sheen_apply_layers_target(fast, target, fast->rest_sheen_pending, np);
    }
    fast->rest_sheen_pending_count = 0;
    fast->rest_tick_active = NULL;
    fast->rest_pass = false;
    fast->plate_mode = RF_PLATE_NONE;
    fast->plate_mid_cur = NULL;
    fast->stats.finish_us += rf_since_us(t0);
}

static inline uint16_t rf_prim_apply_glint(struct render_fast *fast, uint32_t s,
                                           uint16_t value, unsigned ta);

/* Fused tap base pass: composes the deferred mid plate copy, REST_TAP
 * primitives, queued sheen layers and (when requested) the full-screen scrim
 * in one row-wise pass over the 240x240 scrim map. Returns true when the
 * scrim was also consumed (or none was requested); returns false without
 * consuming the scrim when the caller must draw it through the generic path. */
bool render_fast_tap_flush(render_ctx_t *ctx, uint8_t scrim_ta)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->tap_deferred) return false;
    uint16_t *target = fast->target;
    const uint16_t *plate = fast->plate_mid_cur;
    if (!target || !plate || fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W) {
        fast->tap_deferred = false;
        fast->tap_deferred_rest = false;
        fast->tap_deferred_glint_ta = 0;
        fast->rest_sheen_pending_count = 0;
        fast->rest_tick_active = NULL;
        fast->plate_mid_cur = NULL;
        fast->plate_mode = RF_PLATE_NONE;
        return false;
    }
    const uint64_t t0 = rf_now_us();
    const int np = fast->rest_sheen_pending_count;
    const bool rest_tap = fast->tap_deferred_rest;
    const unsigned glint_ta =
        fast->tap_deferred_glint_ta ? fast->tap_deferred_glint_ta
                                    : (fast->plate_glint_ta ? fast->plate_glint_ta : 41U);
    rf_state_map_t *sm = &fast->scrim_map;
    bool scrim_ok = false;
    if (scrim_ta) {
        scrim_ok = sm->valid && sm->map && sm->table && sm->w == APP_RENDER_W / 2 &&
                   sm->h == APP_RENDER_H / 2 && !sm->wide &&
                   rf_state_prepare(sm, scrim_ta);
    }
    const bool use_scrim = scrim_ok && ((uintptr_t)target & 3u) == 0u;
    if (rest_tap && fast->glint_map.valid && fast->rest_prim_pixel_count &&
        fast->rest_prim_glint_id) {
        (void)rf_state_prepare(&fast->glint_map, glint_ta);
    }
    rf_stream_t sl[RF_REST_MAX_SHEEN_PENDING];
    for (int i = 0; i < np; ++i) {
        rf_stream_init(&sl[i], fast, i, fast->rest_sheen_pending);
    }
    const uint32_t P = rest_tap ? fast->rest_prim_pixel_count : 0;
    const uint32_t *pix = fast->rest_prim_pixels;
    uint16_t *pbuf = fast->rest_prim_buf;
    uint8_t *pstate = fast->rest_prim_state;
    uint32_t pc = 0;
    uint32_t scrim_blended = 0;
    const uint8_t *sm8 = use_scrim ? (const uint8_t *)sm->map : NULL;
    const uint8_t *s_tab = use_scrim ? sm->table : NULL;
    const int s_table_states = use_scrim ? (int)sm->table_states : 0;
    const int smw = use_scrim ? sm->w : 0;
    for (int my = 0; my < APP_RENDER_H / 2; ++my) {
        const int y0 = 2 * my;
        uint16_t *tbody = target + (size_t)y0 * APP_RENDER_W;
        const uint16_t *pbody = plate + (size_t)y0 * APP_RENDER_W;
        raylib_lite_rgb565_copy(tbody, pbody, (size_t)2 * APP_RENDER_W);
        const uint32_t row_base = (uint32_t)y0 * (uint32_t)APP_RENDER_W;
        const uint32_t row_end = row_base + 2u * (uint32_t)APP_RENDER_W;
        if (rest_tap && P && pstate) {
            while (pc < P && pix[pc] < row_end) {
                if (pstate[pc] & 1u) {
                    tbody[pix[pc] - row_base] =
                        rf_prim_apply_glint(fast, pc, pbuf[pc], glint_ta);
                }
                ++pc;
            }
        }
        for (int i = 0; i < np; ++i) {
            rf_stream_t *st = &sl[i];
            while (st->has && st->idx < row_end) {
                const uint32_t idx = st->idx;
                target[idx] = rf_stream_apply(st, target[idx]);
                rf_stream_next(st);
            }
        }
        if (use_scrim) {
            const uint8_t *mrow = sm8 + (size_t)my * (size_t)smw;
            uint16_t *r0 = tbody;
            uint16_t *r1 = tbody + APP_RENDER_W;
            for (int mx = 0; mx < smw; ++mx) {
                const uint32_t id = mrow[mx];
                if (!id) continue;
                uint16_t *q0 = r0 + 2 * mx;
                uint16_t *q1 = r1 + 2 * mx;
                if (id != RF_STATE_RARE8 && (int)id <= s_table_states) {
                    const uint8_t *tab =
                        s_tab + (size_t)(id - 1u) * RF_STATE_TABLE_BYTES;
                    rf_state_blend_pair32(q0, tab);
                    rf_state_blend_pair32(q1, tab);
                } else if (id == RF_STATE_RARE8) {
                    const uint32_t packed = rf_state_rare_packed_xy(sm, mx, my);
                    if (!packed) continue;
                    rf_state_blend_pair_packed32(q0, packed, scrim_ta);
                    rf_state_blend_pair_packed32(q1, packed, scrim_ta);
                } else {
                    const uint32_t packed = sm->states[id - 1u];
                    rf_state_blend_pair_packed32(q0, packed, scrim_ta);
                    rf_state_blend_pair_packed32(q1, packed, scrim_ta);
                }
                scrim_blended += 4;
            }
        }
    }
    if (rest_tap && P && pstate) memset(pstate, 0, (size_t)P);
    const uint32_t dt = rf_since_us(t0);
    fast->tap_deferred = false;
    fast->tap_deferred_rest = false;
    fast->tap_deferred_glint_ta = 0;
    fast->rest_sheen_pending_count = 0;
    fast->rest_tick_active = NULL;
    fast->plate_mode = RF_PLATE_NONE;
    fast->plate_mid_cur = NULL;
    fast->stats.plates++;
    fast->stats.fullscreen_ops++;
    fast->stats.fullscreen_px += RF_PLATE_PIXELS;
    fast->stats.opaque_px += RF_PLATE_PIXELS;
    if (use_scrim) {
        fast->stats.scrim_us += dt;
        fast->stats.scanned_px += RF_PLATE_PIXELS;
        fast->stats.blend_px += scrim_blended;
        fast->stats.fullscreen_ops++;
        fast->stats.fullscreen_px += scrim_blended;
    } else {
        fast->stats.copy_us += dt;
    }
    if (scrim_ta && !use_scrim) {
        return false;
    }
    return true;
}

/* Compose the full-screen vignette(242) state map with the black dark-fade
 * primitive blend into one 2x2-block pass. The composed per-state channel
 * tables overwrite the vig table in place (invalidated afterwards so the next
 * plain vignette pass rebuilds the base table). */
bool render_fast_draw_vignette_dark(render_ctx_t *ctx, uint8_t dark_ta)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode || !dark_ta || !fast->target) {
        return false;
    }
    if (fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W) {
        return false;
    }
    uint16_t *target = fast->target;
    if (((uintptr_t)target & 3u) != 0u) return false;
    rf_state_map_t *m = &fast->vig_map;
    if (!m->valid || !m->map || !m->table16 || m->wide || m->w != APP_RENDER_W / 2 ||
        m->h != APP_RENDER_H / 2 || m->table_states != m->state_count ||
        !m->state_count) {
        return false;
    }
    if (!rf_state_prepare(m, 242U)) return false;
    const uint64_t t0 = rf_now_us();
    if (dark_ta >= 255U) {
        raylib_lite_rgb565_fill(target, 0, (size_t)RF_PLATE_PIXELS);
        fast->stats.fullscreen_ops++;
        fast->stats.fullscreen_px += RF_PLATE_PIXELS;
        fast->stats.opaque_px += RF_PLATE_PIXELS;
        fast->stats.dark_us += rf_since_us(t0);
        return true;
    }
    rf_paint_t paint;
    Color black = {0, 0, 0, dark_ta};
    rf_paint_init(&paint, black);
    uint8_t dr[32], dg[64], db[32];
    for (unsigned i = 0; i < 32U; ++i) {
        dr[i] = (uint8_t)((rf_prim_blend(i << 11, &paint) >> 11) & 31U);
        db[i] = (uint8_t)(rf_prim_blend(i, &paint) & 31U);
    }
    for (unsigned i = 0; i < 64U; ++i) {
        dg[i] = (uint8_t)((rf_prim_blend(i << 5, &paint) >> 5) & 63U);
    }
    uint16_t dark_tab[RF_STATE_TABLE16_ENTRIES];
    for (unsigned i = 0; i < 32U; ++i) {
        dark_tab[i] = (uint16_t)(dr[i] << 11);
        dark_tab[96U + i] = (uint16_t)db[i];
    }
    for (unsigned i = 0; i < 64U; ++i) {
        dark_tab[32U + i] = (uint16_t)(dg[i] << 5);
    }
    uint16_t *table = m->table16;
    const uint32_t states = m->state_count;
    for (uint32_t s = 0; s < states; ++s) {
        uint16_t *vt = table + (size_t)s * RF_STATE_TABLE16_ENTRIES;
        for (unsigned i = 0; i < 32U; ++i) {
            vt[i] = (uint16_t)(dr[vt[i] >> 11] << 11);
        }
        for (unsigned i = 0; i < 64U; ++i) {
            vt[32U + i] = (uint16_t)(dg[(vt[32U + i] >> 5) & 63U] << 5);
        }
        for (unsigned i = 0; i < 32U; ++i) {
            vt[96U + i] = (uint16_t)db[vt[96U + i] & 31U];
        }
    }
    m->table_valid = false;
    m->table_ta = 0;
    const uint8_t *m8 = (const uint8_t *)m->map;
    uint32_t blended = 0;
    const int mw = m->w, mh = m->h;
    for (int my = 0; my < mh; ++my) {
        const uint8_t *mrow = m8 + (size_t)my * (size_t)mw;
        uint16_t *r0 = target + (size_t)(2 * my) * (size_t)APP_RENDER_W;
        uint16_t *r1 = r0 + APP_RENDER_W;
        for (int mx = 0; mx < mw; ++mx) {
            const uint32_t id = mrow[mx];
            const uint16_t *tab = id
                ? table + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES
                : dark_tab;
            rf_state_blend_pair32_16(r0 + 2 * mx, tab);
            rf_state_blend_pair32_16(r1 + 2 * mx, tab);
            blended += 4;
        }
    }
    const uint32_t dt = rf_since_us(t0);
    fast->stats.vig_us += dt;
    fast->stats.scanned_px += RF_PLATE_PIXELS;
    fast->stats.blend_px += blended + RF_PLATE_PIXELS;
    fast->stats.fullscreen_ops += 2;
    fast->stats.fullscreen_px += blended + RF_PLATE_PIXELS;
    return true;
}

/* Direct sheen band compositing onto the current framebuffer (sway/tap tail).
 * Matches the canonical sheen tables from the rest path; returns false so the
 * caller can use the generic rotated blit when the geometry is not canonical. */
void render_fast_tap_begin(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (fast) fast->tap_begin_us = rf_now_us();
}

void render_fast_tap_end(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (fast && fast->tap_begin_us) {
        fast->stats.tap_us += rf_since_us(fast->tap_begin_us);
        fast->tap_begin_us = 0;
    }
}

void render_fast_confetti_begin(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (fast) fast->confetti_begin_us = rf_now_us();
}

void render_fast_confetti_end(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (fast && fast->confetti_begin_us) {
        fast->stats.confetti_us += rf_since_us(fast->confetti_begin_us);
        fast->confetti_begin_us = 0;
    }
}

static const rf_petal_table_t *rf_petal_lookup(
    const struct render_fast *fast, const rf_frame_t *fr, int source_x, int source_y,
    int sw, int sh, bool flip_x, float adw, float adh, float rotation, float origin_x,
    float origin_y, float dest_x, float dest_y, unsigned tr, unsigned tg, unsigned tb,
    int *shift_x, int *shift_y);
static void rf_petal_table_apply(struct render_fast *fast, const rf_petal_table_t *t,
                                 int sx, int sy, unsigned ta);

bool render_fast_sheen_blit(render_ctx_t *ctx, Texture2D tex, Rectangle src, bool flip_x,
                            bool flip_y, Rectangle dest, Vector2 origin, float rotation,
                            Color tint)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode || fast->rest_pass || fast->suppress) {
        return false;
    }
    if (fast->sway_petal_capture) {
        (void)rf_sway_capture_petal(fast, tex, src, flip_x, flip_y, dest, origin,
                                    rotation, tint);
        return true;
    }
    if (flip_y || !tint.a) return false;
    if (fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W || !fast->target) {
        return false;
    }
    const int source_x = (int)src.x, source_y = (int)src.y;
    const rf_frame_t *fr = rf_lookup(fast, tex.id, source_x, source_y);
    if (!fr || (int)src.width != (int)fr->w || (int)src.height != (int)fr->h) return false;
    const rf_atlas_t *atlas = &fast->atlases[fr->atlas];
    if (!atlas->valid) return false;
    const float adw = fabsf(dest.width), adh = fabsf(dest.height);
    const bool white = tint.r == 255U && tint.g == 255U && tint.b == 255U;
    if (fast->sway_sheen_capture) {
        if (!white || flip_x || !tint.a) {
            fast->sway_capture_failed = true;
            return true;
        }
        rf_sheen_match_t match;
        if (!rf_sheen_lookup(fast, fr, source_x, source_y, (int)src.width,
                             (int)src.height, adw, adh, rotation, origin.x, origin.y,
                             dest.x, dest.y, &match)) {
            fast->sway_capture_failed = true;
            return true;
        }
        const int ti = (int)(match.table - fast->sheen_tables);
        if (ti < 0 || ti >= RF_SHEEN_TABLE_COUNT ||
            fast->rest_sheen_pending_count >= RF_REST_MAX_SHEEN_PENDING) {
            fast->sway_capture_failed = true;
            return true;
        }
        rf_sheen_pending_t *p =
            &fast->rest_sheen_pending[fast->rest_sheen_pending_count++];
        p->table = ti;
        p->shift_x = match.shift_x;
        p->shift_y = match.shift_y;
        p->ta = tint.a;
        return true;
    }
    const uint64_t t0 = rf_now_us();
    if (!flip_x && white) {
        /* Canonical sheen band tables are always the common case for long
         * rotated bands; continue into the existing white blend path below. */
    } else {
        int psx = 0, psy = 0;
        const rf_petal_table_t *pt = rf_petal_lookup(
            fast, fr, source_x, source_y, (int)src.width, (int)src.height, flip_x,
            adw, adh, rotation, origin.x, origin.y, dest.x, dest.y, tint.r, tint.g,
            tint.b, &psx, &psy);
        if (!pt) return false;
        rf_petal_table_apply(fast, pt, psx, psy, tint.a);
        if (white) fast->stats.sheen_us += rf_since_us(t0);
        return true;
    }
    rf_sheen_match_t match;
    if (!rf_sheen_lookup(fast, fr, source_x, source_y, (int)src.width, (int)src.height,
                         adw, adh, rotation, origin.x, origin.y, dest.x, dest.y, &match)) {
        return false;
    }
    const rf_sheen_table_t *t = match.table;
    const unsigned ta = tint.a;
    const uint8_t *base = rf_sheen_state_prepare((rf_sheen_table_t *)t, ta);
    uint16_t *target = fast->target;
    const int sx = match.shift_x, sy = match.shift_y;
    const uint32_t sc = t->state_count;
    const bool has_states = t->states != NULL;
    for (uint32_t si = 0; si < t->span_count; ++si) {
        const rf_sheen_span_t *sp = &t->spans[si];
        const int y = (int)sp->y + sy;
        if (y < 0) continue;
        if (y >= APP_RENDER_H) break;
        const int xa0 = (int)sp->x0 + sx;
        int k0 = 0;
        int k1 = (int)sp->count;
        if (xa0 < 0) k0 = -xa0;
        if (xa0 + k1 > APP_RENDER_W) k1 = APP_RENDER_W - xa0;
        if (k0 >= k1) continue;
        uint16_t *row = target + (size_t)y * (size_t)APP_RENDER_W +
                        (size_t)(xa0 + k0);
        const uint8_t *st_arr = t->state + sp->off;
        for (int k = k0; k < k1; ++k) {
            const uint8_t st = st_arr[k];
            uint16_t v = row[k - k0];
            if (base && st < sc) {
                v = rf_state_blend_px(v, base + (size_t)st * RF_STATE_TABLE_BYTES);
            } else {
                uint32_t packed = 0;
                if (has_states && st < sc) packed = t->states[st];
                else if (t->packed_fb) packed = t->packed_fb[sp->off + (uint32_t)k];
                if (packed) v = rf_blend_white_a(v, packed, (packed >> 24) * ta);
            }
            row[k - k0] = v;
        }
    }
    fast->stats.draws++;
    fast->stats.scanned_px += t->pix_count;
    fast->stats.blend_px += t->pix_count;
    fast->stats.sheen_us += rf_since_us(t0);
    return true;
}

static int rf_py_round(double v)
{
    double f = floor(v);
    double diff = v - f;
    if (diff > 0.5) return (int)(f + 1.0);
    if (diff < 0.5) return (int)f;
    int fi = (int)f;
    return (fi & 1) ? fi + 1 : fi;
}

/* Sway branch base composition: opaque hero pose covering the full 480x480
 * frame followed by the fullscreen soft overlay. Echo passes are fully
 * overwritten because the zoomed/tilted pose always covers the screen; when
 * that precondition fails we return false before writing so the caller can
 * use the generic layered path. Petals/glints/sheen/tap/vignette are applied
 * afterwards by the normal fast drawing helpers. */
static inline uint16_t rf_pose_soft_apply(const uint16_t *soft_tab, uint32_t soft_states,
                                       uint32_t id, uint16_t v)
{
    if (!id || id > soft_states) return v;
    return (uint16_t)rf_state_blend_px16(
        v, soft_tab + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES);
}

static inline uint16_t rf_pose_pixel_exact(const rf_atlas_t *atlas, const rf_frame_t *fr,
                                           float dest_x, float dest_y, float ox, float oy,
                                           float kf, float cs, float sn, float swf,
                                           float shf, int x, int y, uint16_t bg,
                                           const uint16_t *soft_tab, uint32_t soft_states,
                                           uint32_t id)
{
    float dx = (float)x + 0.5f - dest_x;
    float dy = (float)y + 0.5f - dest_y;
    float lx = dx * cs + dy * sn + ox;
    float ly = -dx * sn + dy * cs + oy;
    uint16_t v = bg;
    if (!(lx < 0.0f || ly < 0.0f || lx >= kf || ly >= kf)) {
        int sx = (int)(lx * swf / kf);
        int sy = (int)(ly * shf / kf);
        int ax = (int)fr->x + sx;
        int ay = (int)fr->y + sy;
        if ((unsigned)ax < (unsigned)atlas->width &&
            (unsigned)ay < (unsigned)atlas->height) {
            v = atlas->rgb[(size_t)ay * (size_t)atlas->width + (size_t)ax];
        }
    }
    return rf_pose_soft_apply(soft_tab, soft_states, id, v);
}

/* Q20.12 fixed-point safety test: the value is away from the source bounds
 * and from an integer pixel boundary by a margin well above the combined
 * fixed/float32 rounding error, so floor(v / 2^20) equals the Engine float
 * mapping without evaluating floats per pixel. */
static inline bool rf_pose_fixed_safe(int32_t v, int32_t vmax, int32_t margin)
{
    if (v < margin || v > vmax) return false;
    const uint32_t frac = (uint32_t)v & ((1u << 20) - 1u);
    return frac >= (uint32_t)margin && frac <= (1u << 20) - (uint32_t)margin;
}

bool render_fast_sway_base(render_ctx_t *ctx, float cx, float cy, float size, float rot,
                           uint8_t soft_a8)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode || fast->rest_pass || fast->suppress ||
        fast->bake) {
        return false;
    }
    if (fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W || !fast->target || !fast->soft_map.valid) {
        return false;
    }
    int k = (int)lroundf(size);
    if (k < 2) k = 2;
    int frame_idx = k <= 516 ? APP_RENDER_HERO_480 : APP_RENDER_HERO_552;
    Rectangle src = ctx->hero_src[frame_idx];
    const rf_frame_t *fr =
        rf_lookup(fast, ctx->hero.atlas.texture.id, (int)src.x, (int)src.y);
    if (!fr || (int)src.width != (int)fr->w || (int)src.height != (int)fr->h ||
        !fr->opaque) {
        return false;
    }
    const rf_atlas_t *atlas = &fast->atlases[fr->atlas];
    if (!atlas->valid) return false;
    uint16_t *target = fast->target;
    rf_state_map_t *soft = &fast->soft_map;
    if (!rf_state_prepare(soft, soft_a8)) return false;
    if (soft->w != APP_RENDER_W / 2 || soft->h != APP_RENDER_H / 2 ||
        soft->wide || soft->table_states < soft->state_count ||
        !soft->table16 || ((uintptr_t)target & 3u) != 0u) {
        return false;
    }
    const uint16_t *soft_tab = soft->table16;
    const uint32_t soft_states = soft->state_count;
    const uint8_t *soft_map = (const uint8_t *)soft->map;
    const int soft_w = soft->w;
    const uint16_t bg_px = fast->sway_bg_px;
    const uint64_t t0 = rf_now_us();

    if (fabsf(rot) < 0.05f) {
        const int left = rf_py_round((double)cx - (double)k * 0.5);
        const int top = rf_py_round((double)cy - (double)k * 0.5);
        if (left > 0 || top > 0 || left + k < APP_RENDER_W || top + k < APP_RENDER_H) {
            return false;
        }
        const int isw = (int)src.width, ish = (int)src.height;
        rf_sample_step_t xstep = rf_sample_step(-left, isw, k);
        int16_t xmap[APP_RENDER_W];
        bool x_all_valid = true;
        for (int x = 0; x < APP_RENDER_W; ++x) {
            int sx = rf_sample_next(&xstep);
            if (sx < 0 || sx >= isw) x_all_valid = false;
            xmap[x] = (sx >= 0 && sx < isw) ? (int16_t)sx : (int16_t)-1;
        }
        rf_sample_step_t ystep = rf_sample_step(-top, ish, k);
        uint32_t opaque = 0, blended = 0;
        const int atlas_w = atlas->width, atlas_h = atlas->height;
        const int fx = (int)fr->x, fy = (int)fr->y;
        const uint8_t *soft_flags = soft->state_flags;
        if (x_all_valid && fr->opaque) {
            for (int y = 0; y < APP_RENDER_H; ++y) {
                int sy = rf_sample_next(&ystep);
                if (sy < 0 || sy >= ish) continue;
                const int ay = fy + sy;
                if ((unsigned)ay >= (unsigned)atlas_h) continue;
                const uint16_t *srcrow =
                    atlas->rgb + (size_t)ay * (size_t)atlas_w + fx;
                uint16_t *dst = target + (size_t)y * (size_t)APP_RENDER_W;
                const uint8_t *mrow = soft_map + (size_t)(y >> 1) * (size_t)soft_w;
                for (int x = 0; x < APP_RENDER_W; x += 2) {
                    const uint32_t id = mrow[x >> 1];
                    uint16_t v0 = srcrow[xmap[x]];
                    uint16_t v1 = srcrow[xmap[x + 1]];
                    if (id) {
                        blended += 2u;
                        if (!soft_flags || soft_flags[id]) {
                            const uint16_t *tab =
                                soft_tab + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES;
                            v0 = rf_state_blend_px16(v0, tab);
                            v1 = rf_state_blend_px16(v1, tab);
                        }
                    } else {
                        opaque += 2u;
                    }
                    uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
                    memcpy(dst + x, &out, sizeof(out));
                }
            }
        } else {
            for (int y = 0; y < APP_RENDER_H; ++y) {
                int sy = rf_sample_next(&ystep);
                if (sy < 0 || sy >= ish) continue;
                const int ay = fy + sy;
                if ((unsigned)ay >= (unsigned)atlas_h) continue;
                const uint16_t *srcrow =
                    atlas->rgb + (size_t)ay * (size_t)atlas_w + fx;
                uint16_t *dst = target + (size_t)y * (size_t)APP_RENDER_W;
                const uint8_t *mrow = soft_map + (size_t)(y >> 1) * (size_t)soft_w;
                for (int x = 0; x < APP_RENDER_W; x += 2) {
                    const int sx0 = xmap[x];
                    const int sx1 = xmap[x + 1];
                    const uint32_t id = mrow[x >> 1];
                    uint16_t v0 = sx0 >= 0 ? srcrow[sx0] : dst[x];
                    uint16_t v1 = sx1 >= 0 ? srcrow[sx1] : dst[x + 1];
                    if (id) {
                        if (id <= soft_states) {
                            const uint16_t *tab =
                                soft_tab + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES;
                            v0 = rf_state_blend_px16(v0, tab);
                            v1 = rf_state_blend_px16(v1, tab);
                        }
                        if (sx0 >= 0) ++blended;
                        if (sx1 >= 0) ++blended;
                    } else {
                        if (sx0 >= 0) ++opaque;
                        if (sx1 >= 0) ++opaque;
                    }
                    uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
                    memcpy(dst + x, &out, sizeof(out));
                }
            }
        }
        fast->stats.draws++;
        fast->stats.opaque_px += opaque;
        fast->stats.blend_px += blended;
        fast->stats.fullscreen_ops++;
        fast->stats.fullscreen_px += opaque + blended;
        fast->stats.pose_us += rf_since_us(t0);
        return true;
    }

    int nw = 0, nh = 0;
    rf_pil_rot_bounds(k, k, (double)rot, &nw, &nh);
    const double dx0 = (double)rf_py_round((double)cx - (double)nw * 0.5);
    const double dy0 = (double)rf_py_round((double)cy - (double)nh * 0.5);
    const float dest_x = (float)(dx0 + (double)nw * 0.5);
    const float dest_y = (float)(dy0 + (double)nh * 0.5);
    const float ox = (float)k * 0.5f, oy = (float)k * 0.5f;
    const float rotation = -rot;
    const float rad = (fabsf(rotation) >= 360.0f ? fmodf(rotation, 360.0f) : rotation) *
                      0.01745329252f;
    const float cs = cosf(rad), sn = sinf(rad);
    const float kf = (float)k;
    /* Verify the transformed pose quad contains all four screen corners. */
    static const float corner[4][2] = {
        {0.5f, 0.5f}, {479.5f, 0.5f}, {479.5f, 479.5f}, {0.5f, 479.5f}};
    for (int i = 0; i < 4; ++i) {
        const float dx = corner[i][0] - dest_x;
        const float dy = corner[i][1] - dest_y;
        const float lx = dx * cs + dy * sn + ox;
        const float ly = -dx * sn + dy * cs + oy;
        if (!(lx >= 0.0f && ly >= 0.0f && lx < kf && ly < kf)) return false;
    }
    const int sw = (int)src.width, sh = (int)src.height;
    const float swf = (float)sw, shf = (float)sh;
    const int atlas_w = atlas->width, atlas_h = atlas->height;
    const int fx0 = (int)fr->x, fy0 = (int)fr->y;
    const double ratio_x = (double)sw / (double)kf;
    const double ratio_y = (double)sh / (double)kf;
    const double csf = (double)cs, snf = (double)sn;
    const double dxc = 0.5 - (double)dest_x;
    const double dyc = 0.5 - (double)dest_y;
    const double oxd = (double)ox, oyd = (double)oy;
    const double scale_d = (double)(1 << 20);
    const int32_t Aq = (int32_t)llround(csf * ratio_x * scale_d);
    const int32_t Bq = (int32_t)llround(snf * ratio_x * scale_d);
    const int32_t Cq = (int32_t)llround((dxc * csf + dyc * snf + oxd) * ratio_x * scale_d);
    const int32_t Dq = (int32_t)llround(-snf * ratio_y * scale_d);
    const int32_t Eq = (int32_t)llround(csf * ratio_y * scale_d);
    const int32_t Fq = (int32_t)llround((-dxc * snf + dyc * csf + oyd) * ratio_y * scale_d);
    const int32_t margin = 4096;
    const int32_t maxx = (int32_t)((double)sw * scale_d) - margin;
    const int32_t maxy = (int32_t)((double)sh * scale_d) - margin;
    const uint8_t *soft_flags = soft->state_flags;
    /* Fast branchless path for the steady sway pose: hero552 maps 1:1 and
     * covers the full screen. Verify the linear Q20.12 mapping corners stay
     * inside the source with the same margin the generic kernel requires, so
     * no per-pixel bound/fraction safety checks are needed. */
    bool pose_fast = fr->opaque != 0;
    if (pose_fast) {
        static const int cx[4] = {0, APP_RENDER_W - 1, 0, APP_RENDER_W - 1};
        static const int cy[4] = {0, 0, APP_RENDER_H - 1, APP_RENDER_H - 1};
        for (int ci = 0; ci < 4; ++ci) {
            const int64_t axv = (int64_t)Aq * cx[ci] + (int64_t)Bq * cy[ci] + Cq;
            const int64_t ayv = (int64_t)Dq * cx[ci] + (int64_t)Eq * cy[ci] + Fq;
            if (axv < margin || axv > maxx || ayv < margin || ayv > maxy) {
                pose_fast = false;
                break;
            }
        }
    }
    uint32_t opaque = 0, blended = 0;
    if (pose_fast) {
        const uint16_t *srcbase = atlas->rgb;
        const int aw = atlas_w;
        const uint8_t *sm = soft_map;
        for (int y = 0; y < APP_RENDER_H; ++y) {
            int32_t ax = (int32_t)((int64_t)Bq * (int64_t)y + (int64_t)Cq);
            int32_t ay = (int32_t)((int64_t)Eq * (int64_t)y + (int64_t)Fq);
            uint16_t *drow = target + (size_t)y * (size_t)APP_RENDER_W;
            const uint8_t *mrow = sm + (size_t)(y >> 1) * (size_t)soft_w;
            for (int x = 0; x < APP_RENDER_W; x += 2) {
                const uint32_t id = mrow[x >> 1];
                const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
                const uint32_t f0x = (uint32_t)ax & 0xFFFFFu;
                const uint32_t f0y = (uint32_t)ay & 0xFFFFFu;
                const uint32_t f1x = (uint32_t)ax1 & 0xFFFFFu;
                const uint32_t f1y = (uint32_t)ay1 & 0xFFFFFu;
                unsigned v0, v1;
                if (f0x - 4096u <= 1040384u && f0y - 4096u <= 1040384u &&
                    f1x - 4096u <= 1040384u && f1y - 4096u <= 1040384u) {
                    const int sx0 = ax >> 20, sy0 = ay >> 20;
                    const int sx1 = ax1 >> 20, sy1 = ay1 >> 20;
                    v0 = srcbase[(size_t)(fy0 + sy0) * (size_t)aw +
                                 (size_t)(fx0 + sx0)];
                    v1 = srcbase[(size_t)(fy0 + sy1) * (size_t)aw +
                                 (size_t)(fx0 + sx1)];
                    if (id && (!soft_flags || soft_flags[id])) {
                        const uint16_t *tab =
                            soft_tab + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES;
                        v0 = rf_state_blend_px16(v0, tab);
                        v1 = rf_state_blend_px16(v1, tab);
                    }
                } else {
                    v0 = rf_pose_pixel_exact(atlas, fr, dest_x, dest_y, ox, oy, kf,
                                             cs, sn, swf, shf, x, y, bg_px, soft_tab,
                                             soft_states, id);
                    v1 = rf_pose_pixel_exact(atlas, fr, dest_x, dest_y, ox, oy, kf,
                                             cs, sn, swf, shf, x + 1, y, bg_px,
                                             soft_tab, soft_states, id);
                }
                if (id) blended += 2u;
                else opaque += 2u;
                const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
                memcpy(drow + x, &out, sizeof(out));
                ax += 2 * Aq;
                ay += 2 * Dq;
            }
        }
        (void)atlas_h;
        fast->stats.draws++;
        fast->stats.opaque_px += opaque;
        fast->stats.blend_px += blended;
        fast->stats.fullscreen_ops++;
        fast->stats.fullscreen_px += opaque + blended;
        fast->stats.pose_us += rf_since_us(t0);
        return true;
    }
    for (int y = 0; y < APP_RENDER_H; ++y) {
        int32_t ax = (int32_t)((int64_t)Bq * (int64_t)y + (int64_t)Cq);
        int32_t ay = (int32_t)((int64_t)Eq * (int64_t)y + (int64_t)Fq);
        uint16_t *drow = target + (size_t)y * (size_t)APP_RENDER_W;
        const uint8_t *mrow = soft_map + (size_t)(y >> 1) * (size_t)soft_w;
        for (int x = 0; x < APP_RENDER_W; x += 2) {
            const int32_t ax0 = ax, ay0 = ay;
            const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
            const uint32_t id = mrow[x >> 1];
            const uint16_t *tab = (id && id <= soft_states)
                ? soft_tab + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES
                : NULL;
            unsigned v0, v1;
            if (rf_pose_fixed_safe(ax0, maxx, margin) &&
                rf_pose_fixed_safe(ay0, maxy, margin) &&
                rf_pose_fixed_safe(ax1, maxx, margin) &&
                rf_pose_fixed_safe(ay1, maxy, margin)) {
                const int sx0 = ax0 >> 20, sy0 = ay0 >> 20;
                const int sx1 = ax1 >> 20, sy1 = ay1 >> 20;
                v0 = atlas->rgb[(size_t)(fy0 + sy0) * (size_t)atlas_w +
                                (size_t)(fx0 + sx0)];
                v1 = atlas->rgb[(size_t)(fy0 + sy1) * (size_t)atlas_w +
                                (size_t)(fx0 + sx1)];
                if (tab) {
                    v0 = rf_state_blend_px16(v0, tab);
                    v1 = rf_state_blend_px16(v1, tab);
                }
            } else {
                v0 = rf_pose_pixel_exact(atlas, fr, dest_x, dest_y, ox, oy, kf, cs,
                                         sn, swf, shf, x, y, bg_px, soft_tab,
                                         soft_states, id);
                v1 = rf_pose_pixel_exact(atlas, fr, dest_x, dest_y, ox, oy, kf, cs,
                                         sn, swf, shf, x + 1, y, bg_px, soft_tab,
                                         soft_states, id);
            }
            if (id) blended += 2;
            else opaque += 2;
            const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
            memcpy(drow + x, &out, sizeof(out));
            ax += 2 * Aq;
            ay += 2 * Dq;
        }
    }
    (void)atlas_h;
    fast->stats.draws++;
    fast->stats.opaque_px += opaque;
    fast->stats.blend_px += blended;
    fast->stats.fullscreen_ops++;
    fast->stats.fullscreen_px += opaque + blended;
    fast->stats.pose_us += rf_since_us(t0);
    return true;
}

static bool rf_rest_set_level(struct render_fast *fast, int target)
{
    if (!fast->rest_ready || target < 0 || target >= RF_REST_LEVEL_COUNT) return false;
    bool changed = false;
    while (fast->rest_level < target) {
        changed = true;
        const int l = ++fast->rest_level;
        const rf_delta_t *d = fast->rest_mid_deltas[l];
        uint32_t n = fast->rest_mid_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->rest_mid_cur[d[i].idx] = d[i].next;
        d = fast->rest_mid41_deltas[l];
        n = fast->rest_mid41_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->rest_mid41_cur[d[i].idx] = d[i].next;
        d = fast->rest_final_deltas[l];
        n = fast->rest_final_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->rest_final_cur[d[i].idx] = d[i].next;
    }
    while (fast->rest_level > target) {
        changed = true;
        const int l = fast->rest_level--;
        const rf_delta_t *d = fast->rest_mid_deltas[l];
        uint32_t n = fast->rest_mid_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->rest_mid_cur[d[i].idx] = d[i].prev;
        d = fast->rest_mid41_deltas[l];
        n = fast->rest_mid41_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->rest_mid41_cur[d[i].idx] = d[i].prev;
        d = fast->rest_final_deltas[l];
        n = fast->rest_final_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) fast->rest_final_cur[d[i].idx] = d[i].prev;
    }
    if (changed && fast->rest_prim_level_base && fast->rest_prim_base &&
        fast->rest_prim_pixel_count) {
        memcpy(fast->rest_prim_level_base,
               fast->rest_prim_base +
                   (size_t)fast->rest_level * (size_t)fast->rest_prim_pixel_count,
               (size_t)fast->rest_prim_pixel_count * sizeof(uint16_t));
    }
    return true;
}

static bool rf_rest_tick_ok(const struct render_fast *fast, int tick_rel)
{
    if (tick_rel < 0 || tick_rel >= fast->rest_tick_count) return false;
    const rf_rest_tick_t *tick = &fast->rest_ticks[tick_rel];
    return tick->valid && tick->level >= 0 && tick->level < RF_REST_LEVEL_COUNT;
}

bool render_fast_rest_path_available(const render_ctx_t *ctx, int tick_rel, float t)
{
    const struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->rest_ready) return false;
    if (rf_rest_tick_ok(fast, tick_rel)) return true;
    return t >= RF_STEADY_MIN_T && fast->rest_steady_ready;
}

void render_fast_set_prim_back(render_ctx_t *ctx, bool back)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (fast) fast->prim_back = back;
}

void render_fast_note_pre_petals(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || !fast->capture_pre_petal || !fast->rest_pre_petal ||
        !fast->rest_back_idx_bake || !fast->rest_back_count) {
        return;
    }
    if (fast->capture_level < 0 || fast->capture_level >= RF_REST_LEVEL_COUNT) return;
    uint16_t *dst = fast->rest_pre_petal +
                    (size_t)fast->capture_level * (size_t)fast->rest_back_count;
    const uint16_t *target = fast->target;
    const size_t stride = fast->stride;
    for (uint32_t slot = 0; slot < fast->rest_back_count; ++slot) {
        uint32_t idx = fast->rest_back_idx_bake[slot];
        int x = (int)(idx % (uint32_t)APP_RENDER_W);
        int y = (int)(idx / (uint32_t)APP_RENDER_W);
        if (x < fast->tw && y < fast->th) dst[slot] = target[(size_t)y * stride + x];
    }
}

bool render_fast_copy_rest_plate(render_ctx_t *ctx, int index, int tick_rel,
                                 bool *skip_primitives)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (skip_primitives) *skip_primitives = false;
    if (!fast || !fast->active || ctx->coverage_mode || !fast->rest_ready ||
        fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W || !fast->glint_map.valid ||
        !fast->vig_map.valid || index < 0 || index >= RF_REST_LEVEL_COUNT) {
        return false;
    }
    fast->rest_sheen_pending_count = 0;
    fast->rest_tick_active = NULL;
    const rf_rest_tick_t *tick = rf_rest_tick_ok(fast, tick_rel)
                                     ? &fast->rest_ticks[tick_rel]
                                     : NULL;
    if (!tick && !fast->rest_steady_ready) return false;
    const int level = tick ? tick->level : index;
    uint64_t t0 = rf_now_us();
    if (!rf_rest_set_level(fast, level)) return false;
    fast->stats.level_us += rf_since_us(t0);
    t0 = rf_now_us();
    rf_copy_plate_to_fb(fast, fast->rest_final_cur);
    fast->stats.copy_us += rf_since_us(t0);
    fast->stats.fullscreen_ops++;
    fast->stats.fullscreen_px += RF_PLATE_PIXELS;
    fast->stats.opaque_px += RF_PLATE_PIXELS;
    fast->stats.plates++;
    fast->rest_pass = true;
    fast->plate_mode = RF_PLATE_REST;
    fast->plate_mid_cur = fast->rest_mid_cur;
    if (tick) {
        t0 = rf_now_us();
        uint16_t *target = fast->target;
        uint32_t entry = 0, rank = 0;
        for (uint32_t ri = 0; ri < tick->run_count; ++ri) {
            const rf_tick_run_t *r = &tick->runs[ri];
            uint16_t *dst = target + r->idx;
            for (uint32_t k = 0; k < r->count; ++k, ++entry) {
                if (rf_tick_final_differs(tick, entry)) {
                    dst[k] = tick->final_diff[rank++];
                } else {
                    dst[k] = tick->mid[entry];
                }
            }
        }
        fast->stats.tick_us += rf_since_us(t0);
        fast->rest_tick_active = tick;
        if (skip_primitives) *skip_primitives = true;
    }
    return true;
}

/* Rest + tap tail base: copy glints(glint_a8) over the settled base plate and
 * route primitives/sheen into the REST_TAP finish (no vignette; the caller
 * applies tap overlays, then vignette and dark). Early-tick frames stay on the
 * generic path so no tick bitmap is needed. */
bool render_fast_copy_rest_tap_plate(render_ctx_t *ctx, int index, int tick_rel,
                                     uint8_t glint_a8)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode || !fast->rest_ready ||
        fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W || !fast->glint_map.valid ||
        !fast->rest_mid_cur || !fast->rest_mid41_cur ||
        (glint_a8 != 31U && glint_a8 != 41U) ||
        index < 0 || index >= RF_REST_LEVEL_COUNT ||
        !fast->rest_steady_ready || rf_rest_tick_ok(fast, tick_rel)) {
        return false;
    }
    fast->rest_sheen_pending_count = 0;
    fast->rest_tick_active = NULL;
    uint64_t t0 = rf_now_us();
    if (!rf_rest_set_level(fast, index)) return false;
    fast->stats.level_us += rf_since_us(t0);
    const uint16_t *plate = (glint_a8 == 41U) ? fast->rest_mid41_cur : fast->rest_mid_cur;
    /* Defer the copy, REST_TAP primitives and sheen until the first scrim
     * pass so the whole under-tap composition runs as one row-wise pass. */
    fast->rest_pass = true;
    fast->plate_mode = RF_PLATE_REST_TAP;
    fast->plate_mid_cur = plate;
    fast->plate_glint_ta = glint_a8;
    fast->tap_deferred = true;
    fast->tap_deferred_rest = true;
    fast->tap_deferred_glint_ta = glint_a8;
    return true;
}

static inline uint16_t rf_prim_apply_glint(struct render_fast *fast, uint32_t s,
                                           uint16_t value, unsigned ta)
{
    const uint16_t gid = fast->rest_prim_glint_id
                             ? fast->rest_prim_glint_id[s] : 0u;
    if (!gid) return value;
    if (gid != RF_PRIM_GLINT_FALLBACK && fast->glint_map.table) {
        return rf_state_blend_px(
            value, fast->glint_map.table +
                       (size_t)(gid - 1u) * RF_STATE_TABLE_BYTES);
    }
    const uint32_t packed = fast->rest_prim_glint_packed
                                ? fast->rest_prim_glint_packed[s] : 0u;
    if (!packed) return value;
    return rf_overlay_blend_white(value, packed, ta);
}

static inline uint16_t rf_prim_apply_vig_id(const struct render_fast *fast, uint32_t s,
                                            uint16_t value)
{
    const uint8_t vid = fast->rest_prim_vig_id ? fast->rest_prim_vig_id[s] : 0u;
    if (!vid || !fast->vig_map.table16) return value;
    return (uint16_t)rf_state_blend_px16(
        value, fast->vig_map.table16 +
                   (size_t)(vid - 1u) * RF_STATE_TABLE16_ENTRIES);
}

static inline uint16_t rf_apply_vig_xy(const struct render_fast *fast, int x, int y,
                                       uint16_t value)
{
    const rf_state_map_t *m = &fast->vig_map;
    if (!m->valid || !m->map || !m->table16) return value;
    const int vx = fast->vig_xmap[x];
    const int vy = fast->vig_ymap[y];
    if ((unsigned)vx >= (unsigned)m->w || (unsigned)vy >= (unsigned)m->h) return value;
    const uint32_t id =
        ((const uint8_t *)m->map)[(uint32_t)vy * (uint32_t)m->w + (uint32_t)vx];
    if (!id) return value;
    if (id <= m->table_states) {
        return (uint16_t)rf_state_blend_px16(
            value, m->table16 +
                       (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES);
    }
    return rf_overlay_blend_white(value, m->states[id - 1u], 242U);
}

static void rf_rest_finish_tick_merge(struct render_fast *fast, int np,
                                      rf_sheen_iter_t *its)
{
    const rf_rest_tick_t *tick = fast->rest_tick_active;
    uint16_t *target = fast->target;
    const uint16_t *mid = fast->rest_mid_cur;
    if (!mid) return;
    if (np > 0 && np <= 2) {
        rf_stream_t st[2];
        for (int i = 0; i < np; ++i) {
            rf_stream_init(&st[i], fast, i, fast->rest_sheen_pending);
        }
        if (np == 1) {
            rf_stream_t *a = &st[0];
            while (a->has) {
                const uint32_t idx = a->idx;
                const uint32_t di = tick ? rf_tick_delta_lookup(tick, idx) : 0xFFFFFFFFu;
                uint16_t value = di != 0xFFFFFFFFu ? rf_tick_mid_at(tick, di) : mid[idx];
                value = rf_stream_apply(a, value);
                value = rf_apply_vig_xy(fast, a->px, a->y, value);
                target[idx] = value;
                rf_stream_next(a);
            }
        } else {
            rf_stream_t *a = &st[0];
            rf_stream_t *b = &st[1];
            while (a->has || b->has) {
                const uint32_t ia = a->has ? a->idx : 0xFFFFFFFFu;
                const uint32_t ib = b->has ? b->idx : 0xFFFFFFFFu;
                const uint32_t idx = ia < ib ? ia : ib;
                const uint32_t di = tick ? rf_tick_delta_lookup(tick, idx) : 0xFFFFFFFFu;
                uint16_t value = di != 0xFFFFFFFFu ? rf_tick_mid_at(tick, di) : mid[idx];
                int x = 0, y = 0;
                if (ia == idx) {
                    value = rf_stream_apply(a, value);
                    x = a->px;
                    y = a->y;
                }
                if (ib == idx) {
                    value = rf_stream_apply(b, value);
                    if (ia != idx) {
                        x = b->px;
                        y = b->y;
                    }
                }
                value = rf_apply_vig_xy(fast, x, y, value);
                target[idx] = value;
                if (ia == idx) rf_stream_next(a);
                if (ib == idx) rf_stream_next(b);
            }
        }
        return;
    }
    for (;;) {
        bool any = false;
        uint32_t min = 0xFFFFFFFFu;
        for (int i = 0; i < np; ++i) {
            if (its[i].has && its[i].idx <= min) {
                any = true;
                min = its[i].idx;
            }
        }
        if (!any) break;
        const uint32_t di = tick ? rf_tick_delta_lookup(tick, min) : 0xFFFFFFFFu;
        uint16_t value = di != 0xFFFFFFFFu ? rf_tick_mid_at(tick, di) : mid[min];
        int vy = 0, vx = 0;
        bool got = false;
        for (int i = 0; i < np; ++i) {
            if (its[i].has && its[i].idx == min) {
                value = rf_sheen_apply_px(&its[i], value);
                if (!got) {
                    vx = its[i].x;
                    vy = its[i].y;
                    got = true;
                }
            }
        }
        if (got) value = rf_apply_vig_xy(fast, vx, vy, value);
        target[min] = value;
        for (int i = 0; i < np; ++i) {
            if (its[i].has && its[i].idx == min) rf_sheen_iter_advance(&its[i]);
        }
    }
}

/* ---------------- fast paired span/run/tick merge kernels ---------------- */

typedef struct {
    const uint8_t *map;      /* 240x240 u8 vig state map */
    const uint16_t *table;   /* pre-shifted 256 B state table base (internal) */
} rf_fast_vig_t;

typedef struct {
    const rf_sheen_table_t *t;
    const uint8_t *tab;   /* prepared per-state blend table base */
    int shift_x, shift_y;
    unsigned ta;
} rf_fast_layer_t;

typedef struct {
    const rf_sheen_table_t *t;
    int shift_x, shift_y;
    uint32_t span_i;
    int y, x, end;
    uint32_t off;
    bool has;
} rf_fast_cur_t;

typedef struct {
    struct render_fast *fast;
    uint16_t *target;
    const uint16_t *mid;
    rf_fast_vig_t vig;
    const rf_fast_layer_t *la;
    const rf_fast_layer_t *lb;
    int mode; /* 0 plain, 1 steady primitives, 2 early tick runs */
    uint32_t pc, P;
    const uint32_t *pix;
    uint16_t *pbuf;
    uint8_t *pstate;
    const uint16_t *glint_id;
    const uint32_t *glint_packed;
    const uint8_t *glint_table;
    const rf_rest_tick_t *tick;
    uint32_t tick_ri;
    uint32_t tick_start, tick_end, tick_off;
} rf_fast_merge_t;

static inline uint32_t rf_fast_load32(const void *p)
{
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

static inline void rf_fast_store32(void *p, uint32_t v)
{
    memcpy(p, &v, sizeof(v));
}

static inline uint16_t rf_fast_layer_px(uint16_t v, const uint8_t *tab, uint8_t st)
{
    return rf_state_blend_px(v, tab + (size_t)st * RF_STATE_TABLE_BYTES);
}

static inline uint32_t rf_fast_layer_pair(uint32_t d, const uint8_t *tab,
                                          const uint8_t *st)
{
    const uint16_t o0 = rf_fast_layer_px((uint16_t)d, tab, st[0]);
    const uint16_t o1 = rf_fast_layer_px((uint16_t)(d >> 16), tab, st[1]);
    return (uint32_t)o0 | ((uint32_t)o1 << 16);
}

static inline uint32_t rf_fast_vig_pair(uint32_t d, uint32_t id, const uint16_t *vtab)
{
    if (!id) return d;
    const uint16_t *tab = vtab + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES;
    const uint16_t o0 = rf_state_blend_px16((uint16_t)d, tab);
    const uint16_t o1 = rf_state_blend_px16((uint16_t)(d >> 16), tab);
    return (uint32_t)o0 | ((uint32_t)o1 << 16);
}

static inline uint16_t rf_fast_vig_px(uint16_t v, const uint8_t *vrow, int x,
                                      const uint16_t *vtab)
{
    const uint32_t id = vrow[x >> 1];
    if (!id) return v;
    return (uint16_t)rf_state_blend_px16(
        v, vtab + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES);
}

static inline uint16_t rf_fast_apply_px_mask(uint16_t v, int mask,
                                             const rf_fast_layer_t *la,
                                             const rf_fast_layer_t *lb,
                                             const uint8_t *sa, const uint8_t *sb)
{
    if (mask & 1) v = rf_fast_layer_px(v, la->tab, sa[0]);
    if (mask & 2) v = rf_fast_layer_px(v, lb->tab, sb[0]);
    return v;
}

static void rf_fast_seg_mid(uint16_t *trow, const uint16_t *mrow, const uint8_t *vrow,
                            int x0, int x1, int mask, const rf_fast_layer_t *la,
                            const rf_fast_layer_t *lb, const uint8_t *sa0,
                            const uint8_t *sb0, const uint16_t *vtab)
{
    if (x0 >= x1) return;
    int x = x0;
    if (x & 1) {
        uint16_t v = mrow[x];
        v = rf_fast_apply_px_mask(v, mask, la, lb, sa0, sb0);
        v = rf_fast_vig_px(v, vrow, x, vtab);
        trow[x] = v;
        ++x;
    }
    const int pairs = (x1 - x) >> 1;
    if (pairs > 0) {
        uint16_t *dp = trow + x;
        const uint16_t *mp = mrow + x;
        const uint8_t *sa = sa0 + (x - x0);
        const uint8_t *sb = sb0 + (x - x0);
        const uint8_t *vp = vrow + (x >> 1);
        if (mask == 1) {
            const uint8_t *tabA = la->tab;
            for (int i = 0; i < pairs; ++i) {
                uint32_t d = rf_fast_load32(mp);
                d = rf_fast_layer_pair(d, tabA, sa);
                d = rf_fast_vig_pair(d, *vp, vtab);
                rf_fast_store32(dp, d);
                mp += 2;
                dp += 2;
                sa += 2;
                ++vp;
            }
        } else if (mask == 2) {
            const uint8_t *tabB = lb->tab;
            for (int i = 0; i < pairs; ++i) {
                uint32_t d = rf_fast_load32(mp);
                d = rf_fast_layer_pair(d, tabB, sb);
                d = rf_fast_vig_pair(d, *vp, vtab);
                rf_fast_store32(dp, d);
                mp += 2;
                dp += 2;
                sb += 2;
                ++vp;
            }
        } else {
            const uint8_t *tabA = la->tab;
            const uint8_t *tabB = lb->tab;
            for (int i = 0; i < pairs; ++i) {
                uint32_t d = rf_fast_load32(mp);
                d = rf_fast_layer_pair(d, tabA, sa);
                d = rf_fast_layer_pair(d, tabB, sb);
                d = rf_fast_vig_pair(d, *vp, vtab);
                rf_fast_store32(dp, d);
                mp += 2;
                dp += 2;
                sa += 2;
                sb += 2;
                ++vp;
            }
        }
        x += pairs * 2;
    }
    if (x < x1) {
        const int dx = x - x0;
        uint16_t v = mrow[x];
        v = rf_fast_apply_px_mask(v, mask, la, lb, sa0 + dx, sb0 + dx);
        v = rf_fast_vig_px(v, vrow, x, vtab);
        trow[x] = v;
    }
}

static void rf_fast_seg_tick(uint16_t *trow, const uint8_t *vrow, int x0, int x1,
                             int mask, const rf_fast_layer_t *la,
                             const rf_fast_layer_t *lb, const uint8_t *sa0,
                             const uint8_t *sb0, const uint16_t *vtab,
                             const uint16_t *vals0)
{
    if (x0 >= x1) return;
    int x = x0;
    if (x & 1) {
        uint16_t v = vals0[0];
        v = rf_fast_apply_px_mask(v, mask, la, lb, sa0, sb0);
        v = rf_fast_vig_px(v, vrow, x, vtab);
        trow[x] = v;
        ++x;
    }
    const int pairs = (x1 - x) >> 1;
    if (pairs > 0) {
        uint16_t *dp = trow + x;
        const uint8_t *sa = sa0 + (x - x0);
        const uint8_t *sb = sb0 + (x - x0);
        const uint8_t *vp = vrow + (x >> 1);
        const uint16_t *tv = vals0 + (x - x0);
        if (mask == 1) {
            const uint8_t *tabA = la->tab;
            for (int i = 0; i < pairs; ++i) {
                const uint32_t d0 = tv[0];
                const uint32_t d1 = tv[1];
                uint32_t d = d0 | (d1 << 16);
                d = rf_fast_layer_pair(d, tabA, sa);
                d = rf_fast_vig_pair(d, *vp, vtab);
                rf_fast_store32(dp, d);
                dp += 2;
                sa += 2;
                ++vp;
                tv += 2;
            }
        } else if (mask == 2) {
            const uint8_t *tabB = lb->tab;
            for (int i = 0; i < pairs; ++i) {
                const uint32_t d0 = tv[0];
                const uint32_t d1 = tv[1];
                uint32_t d = d0 | (d1 << 16);
                d = rf_fast_layer_pair(d, tabB, sb);
                d = rf_fast_vig_pair(d, *vp, vtab);
                rf_fast_store32(dp, d);
                dp += 2;
                sb += 2;
                ++vp;
                tv += 2;
            }
        } else {
            const uint8_t *tabA = la->tab;
            const uint8_t *tabB = lb->tab;
            for (int i = 0; i < pairs; ++i) {
                const uint32_t d0 = tv[0];
                const uint32_t d1 = tv[1];
                uint32_t d = d0 | (d1 << 16);
                d = rf_fast_layer_pair(d, tabA, sa);
                d = rf_fast_layer_pair(d, tabB, sb);
                d = rf_fast_vig_pair(d, *vp, vtab);
                rf_fast_store32(dp, d);
                dp += 2;
                sa += 2;
                sb += 2;
                ++vp;
                tv += 2;
            }
        }
        x += pairs * 2;
    }
    if (x < x1) {
        const int dx = x - x0;
        uint16_t v = vals0[dx];
        v = rf_fast_apply_px_mask(v, mask, la, lb, sa0 + dx, sb0 + dx);
        v = rf_fast_vig_px(v, vrow, x, vtab);
        trow[x] = v;
    }
}

static inline uint16_t rf_fast_prim_glint31(const rf_fast_merge_t *m, uint32_t s,
                                            uint16_t v)
{
    const uint16_t gid = m->glint_id ? m->glint_id[s] : 0u;
    if (!gid) return v;
    if (gid != RF_PRIM_GLINT_FALLBACK && m->glint_table) {
        return rf_state_blend_px(
            v, m->glint_table + (size_t)(gid - 1u) * RF_STATE_TABLE_BYTES);
    }
    const uint32_t packed = m->glint_packed ? m->glint_packed[s] : 0u;
    if (!packed) return v;
    return rf_overlay_blend_white(v, packed, 31U);
}

static void rf_fast_cur_load_next(rf_fast_cur_t *c)
{
    const rf_sheen_table_t *t = c->t;
    while (c->span_i < t->span_count) {
        const rf_sheen_span_t *sp = &t->spans[c->span_i++];
        const int y = (int)sp->y + c->shift_y;
        if (y < 0) continue;
        if (y >= APP_RENDER_H) {
            c->span_i = t->span_count;
            break;
        }
        const int rawx = (int)sp->x0 + c->shift_x;
        const int raw_end = rawx + (int)sp->count;
        const int x0 = rawx < 0 ? 0 : rawx;
        const int x1 = raw_end > APP_RENDER_W ? APP_RENDER_W : raw_end;
        if (x0 >= x1) continue;
        c->y = y;
        c->x = x0;
        c->end = x1;
        c->off = (uint32_t)sp->off + (uint32_t)(x0 - rawx);
        c->has = true;
        return;
    }
    c->has = false;
    c->y = APP_RENDER_H;
    c->x = 0;
    c->end = 0;
}

static void rf_fast_cur_init(rf_fast_cur_t *c, const rf_fast_layer_t *l)
{
    memset(c, 0, sizeof(*c));
    c->t = l->t;
    c->shift_x = l->shift_x;
    c->shift_y = l->shift_y;
    rf_fast_cur_load_next(c);
}

static inline void rf_fast_cur_advance(rf_fast_cur_t *c, int n)
{
    c->x += n;
    c->off += (uint32_t)n;
    if (c->x >= c->end) rf_fast_cur_load_next(c);
}

static void rf_fast_emit_segment(rf_fast_merge_t *m, int y, int x0, int x1,
                                 const uint8_t *stA, const uint8_t *stB, int mask)
{
    uint16_t *trow = m->target + (size_t)y * APP_RENDER_W;
    const uint8_t *vrow = m->vig.map + (size_t)(y >> 1) * 240u;
    const uint16_t *vtab = m->vig.table;
    if (m->mode == 0) {
        const uint16_t *mrow = m->mid + (size_t)y * APP_RENDER_W;
        rf_fast_seg_mid(trow, mrow, vrow, x0, x1, mask, m->la, m->lb, stA, stB, vtab);
        return;
    }
    const uint32_t row_base = (uint32_t)y * (uint32_t)APP_RENDER_W;
    if (m->mode == 1) {
        const uint16_t *mrow = m->mid + (size_t)y * APP_RENDER_W;
        const uint32_t seg_end = row_base + (uint32_t)x1;
        while (m->pc < m->P && m->pix[m->pc] < row_base + (uint32_t)x0) ++m->pc;
        int x = x0;
        const uint8_t *sa = stA;
        const uint8_t *sb = stB;
        while (x < x1) {
            while (m->pc < m->P && m->pix[m->pc] < row_base + (uint32_t)x) ++m->pc;
            if (m->pc < m->P && m->pix[m->pc] < seg_end) {
                const int px = (int)(m->pix[m->pc] - row_base);
                if (px > x) {
                    rf_fast_seg_mid(trow, mrow, vrow, x, px, mask, m->la, m->lb,
                                    sa, sb, vtab);
                    const int len = px - x;
                    sa += len;
                    sb += len;
                    x = px;
                }
                const uint32_t s = m->pc;
                uint16_t v;
                if (m->pstate[s] & 1u) {
                    v = rf_fast_prim_glint31(m, s, m->pbuf[s]);
                    m->pstate[s] |= 2u;
                } else {
                    v = mrow[px];
                }
                v = rf_fast_apply_px_mask(v, mask, m->la, m->lb, sa, sb);
                v = rf_fast_vig_px(v, vrow, px, vtab);
                trow[px] = v;
                ++x;
                ++sa;
                ++sb;
                ++m->pc;
            } else {
                if (x < x1) {
                    rf_fast_seg_mid(trow, mrow, vrow, x, x1, mask, m->la, m->lb,
                                    sa, sb, vtab);
                }
                break;
            }
        }
        return;
    }
    const rf_rest_tick_t *tick = m->tick;
    const uint16_t *mrow = m->mid + (size_t)y * APP_RENDER_W;
    int x = x0;
    const uint8_t *sa = stA;
    const uint8_t *sb = stB;
    while (x < x1) {
        const uint32_t idx = row_base + (uint32_t)x;
        while (m->tick_ri < tick->run_count) {
            const rf_tick_run_t *r = &tick->runs[m->tick_ri];
            const uint32_t end = (uint32_t)r->idx + (uint32_t)r->count;
            if (end > idx) {
                m->tick_start = r->idx;
                m->tick_end = end;
                m->tick_off = r->off;
                break;
            }
            ++m->tick_ri;
        }
        if (m->tick_ri >= tick->run_count) {
            m->tick_start = UINT32_MAX;
            m->tick_end = UINT32_MAX;
        }
        if (idx >= m->tick_start && idx < m->tick_end) {
            int stop = x1;
            if (m->tick_end < row_base + (uint32_t)x1) {
                stop = (int)(m->tick_end - row_base);
            }
            const uint16_t *vals = tick->mid + (size_t)m->tick_off +
                                   (size_t)(idx - m->tick_start);
            rf_fast_seg_tick(trow, vrow, x, stop, mask, m->la, m->lb, sa, sb,
                             vtab, vals);
            const int len = stop - x;
            sa += len;
            sb += len;
            x = stop;
        } else {
            int stop = x1;
            if (m->tick_start != UINT32_MAX &&
                m->tick_start < row_base + (uint32_t)x1) {
                const int rel = (int)(m->tick_start - row_base);
                if (rel < stop) stop = rel;
            }
            rf_fast_seg_mid(trow, mrow, vrow, x, stop, mask, m->la, m->lb, sa, sb,
                            vtab);
            const int len = stop - x;
            sa += len;
            sb += len;
            x = stop;
        }
    }
}

static void rf_fast_sweep(rf_fast_merge_t *m, int np, const rf_fast_layer_t *layers)
{
    rf_fast_cur_t ca;
    rf_fast_cur_init(&ca, &layers[0]);
    if (np == 1) {
        while (ca.has) {
            const int x0 = ca.x, x1 = ca.end;
            const uint8_t *st = ca.t->state + ca.off;
            rf_fast_emit_segment(m, ca.y, x0, x1, st, st, 1);
            rf_fast_cur_advance(&ca, x1 - x0);
        }
        return;
    }
    rf_fast_cur_t cb;
    rf_fast_cur_init(&cb, &layers[1]);
    while (ca.has || cb.has) {
        if (!cb.has) {
            const int x0 = ca.x, x1 = ca.end;
            const uint8_t *st = ca.t->state + ca.off;
            rf_fast_emit_segment(m, ca.y, x0, x1, st, st, 1);
            rf_fast_cur_advance(&ca, x1 - x0);
            continue;
        }
        if (!ca.has) {
            const int x0 = cb.x, x1 = cb.end;
            const uint8_t *st = cb.t->state + cb.off;
            rf_fast_emit_segment(m, cb.y, x0, x1, st, st, 2);
            rf_fast_cur_advance(&cb, x1 - x0);
            continue;
        }
        if (ca.y < cb.y) {
            const int x0 = ca.x, x1 = ca.end;
            const uint8_t *st = ca.t->state + ca.off;
            rf_fast_emit_segment(m, ca.y, x0, x1, st, st, 1);
            rf_fast_cur_advance(&ca, x1 - x0);
            continue;
        }
        if (cb.y < ca.y) {
            const int x0 = cb.x, x1 = cb.end;
            const uint8_t *st = cb.t->state + cb.off;
            rf_fast_emit_segment(m, cb.y, x0, x1, st, st, 2);
            rf_fast_cur_advance(&cb, x1 - x0);
            continue;
        }
        if (ca.x < cb.x) {
            const int stop = ca.end < cb.x ? ca.end : cb.x;
            const uint8_t *st = ca.t->state + ca.off;
            rf_fast_emit_segment(m, ca.y, ca.x, stop, st, st, 1);
            rf_fast_cur_advance(&ca, stop - ca.x);
            continue;
        }
        if (cb.x < ca.x) {
            const int stop = cb.end < ca.x ? cb.end : ca.x;
            const uint8_t *st = cb.t->state + cb.off;
            rf_fast_emit_segment(m, cb.y, cb.x, stop, st, st, 2);
            rf_fast_cur_advance(&cb, stop - cb.x);
            continue;
        }
        const int stop = ca.end < cb.end ? ca.end : cb.end;
        const uint8_t *sa = ca.t->state + ca.off;
        const uint8_t *sb = cb.t->state + cb.off;
        rf_fast_emit_segment(m, ca.y, ca.x, stop, sa, sb, 3);
        const int len = stop - ca.x;
        rf_fast_cur_advance(&ca, len);
        rf_fast_cur_advance(&cb, len);
    }
}

static bool rf_fast_layer_prepare(struct render_fast *fast, int np,
                                  rf_fast_layer_t *layers)
{
    if (np < 1 || np > 2) return false;
    for (int i = 0; i < np; ++i) {
        const rf_sheen_pending_t *p = &fast->rest_sheen_pending[i];
        if (p->table < 0 || p->table >= RF_SHEEN_TABLE_COUNT) return false;
        rf_sheen_table_t *t = &fast->sheen_tables[p->table];
        if (!t->valid || !t->pix_count || !t->state_count || !t->states ||
            !t->blend_table) {
            return false;
        }
        for (int j = 0; j < i; ++j) {
            if (layers[j].t == t && layers[j].ta != p->ta) return false;
        }
        const uint8_t *base = rf_sheen_state_prepare(t, p->ta);
        if (!base) return false;
        layers[i].t = t;
        layers[i].tab = base;
        layers[i].shift_x = p->shift_x;
        layers[i].shift_y = p->shift_y;
        layers[i].ta = p->ta;
    }
    return true;
}

static bool rf_fast_vig_prepare(struct render_fast *fast, rf_fast_vig_t *vig)
{
    rf_state_map_t *m = &fast->vig_map;
    if (!m->valid || !m->map || !m->table16 || m->wide || m->w != 240 || m->h != 240 ||
        m->table_states != m->state_count || m->rare_count || !m->state_count ||
        fast->vig_w != 240 || fast->vig_h != 240) {
        return false;
    }
    if (!rf_state_prepare(m, 242U)) return false;
    if (!m->table_valid || m->table_ta != 242U) return false;
    vig->map = (const uint8_t *)m->map;
    vig->table = m->table16;
    return true;
}

typedef struct {
    const rf_state_map_t *gm;
    const uint16_t *gmap;
    const uint8_t *gtable0;
    const uint32_t *gstates;
    const uint32_t *grare_packed;
    uint32_t gstate_count;
    uint32_t gtable_states; /* effective runtime glint table cap */
    uint32_t grare_all;
    unsigned gta;
    bool glint_on;
    const uint8_t *vmap;
    const uint16_t *vtable;
    const uint8_t *vflags;
    uint32_t vstate_count;
} rf_sway_fuse_t;

static inline uint16_t rf_sway_glint_px(const rf_sway_fuse_t *f, uint32_t id, int x,
                                        int y, uint16_t v)
{
    if (!f->glint_on || !id) return v;
    if (id == RF_STATE_RARE16) {
        const uint32_t packed = rf_state_rare_packed_xy(f->gm, x, y);
        return packed ? rf_overlay_blend_white(v, packed, f->gta) : v;
    }
    if (id <= f->gtable_states) {
        return rf_state_blend_px(
            v, f->gtable0 + (size_t)id * RF_STATE_TABLE_BYTES);
    }
    if (f->grare_packed && id <= f->grare_all) {
        return (uint16_t)rf_blend_white_packed_a(
            v, f->grare_packed[id - 1u], f->gta);
    }
    if (id <= f->gstate_count) {
        const uint32_t packed = f->gstates ? f->gstates[id - 1u] : 0u;
        return packed ? rf_overlay_blend_white(v, packed, f->gta) : v;
    }
    return v;
}

static inline uint16_t rf_sway_vig_px(const rf_sway_fuse_t *f, uint32_t id, uint16_t v)
{
    if (!id) return v;
    if (id > f->vstate_count) return v;
    if (f->vflags && !f->vflags[id]) return v;
    return (uint16_t)rf_state_blend_px16(
        v, f->vtable + (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES);
}

static void rf_sway_fuse_plain(const rf_sway_fuse_t *f, uint16_t *row, int y, int x0,
                               int x1)
{
    const uint16_t *mrow =
        (const uint16_t *)f->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *vrow = f->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    int x = x0;
    if ((x & 1) && x < x1) {
        uint16_t v = row[x];
        if (f->glint_on) v = rf_sway_glint_px(f, mrow[x], x, y, v);
        v = rf_sway_vig_px(f, vrow[x >> 1], v);
        row[x] = v;
        ++x;
    }
    for (; x + 1 < x1; x += 2) {
        uint32_t ids = 0;
        if (f->glint_on) memcpy(&ids, mrow + x, sizeof(ids));
        const uint32_t id0 = ids & 0xffffu;
        const uint32_t id1 = ids >> 16;
        const uint32_t vid = vrow[x >> 1];
        if (!(id0 | id1) && !vid) continue;
        uint32_t d2;
        memcpy(&d2, row + x, sizeof(d2));
        uint16_t o0 = (uint16_t)d2;
        uint16_t o1 = (uint16_t)(d2 >> 16);
        if (id0) o0 = rf_sway_glint_px(f, id0, x, y, o0);
        if (id1) o1 = rf_sway_glint_px(f, id1, x + 1, y, o1);
        o0 = rf_sway_vig_px(f, vid, o0);
        o1 = rf_sway_vig_px(f, vid, o1);
        d2 = (uint32_t)o0 | ((uint32_t)o1 << 16);
        memcpy(row + x, &d2, sizeof(d2));
    }
    if (x < x1) {
        uint16_t v = row[x];
        if (f->glint_on) v = rf_sway_glint_px(f, mrow[x], x, y, v);
        v = rf_sway_vig_px(f, vrow[x >> 1], v);
        row[x] = v;
    }
}

static void rf_sway_fuse_sheen(const rf_sway_fuse_t *f, uint16_t *row, int y,
                               int x0, int x1, const rf_fast_layer_t *l0,
                               const uint8_t *st0, const rf_fast_layer_t *l1,
                               const uint8_t *st1)
{
    const uint16_t *mrow =
        (const uint16_t *)f->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *vrow = f->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    for (int x = x0; x < x1; ++x) {
        uint16_t v = row[x];
        if (f->glint_on) v = rf_sway_glint_px(f, mrow[x], x, y, v);
        if (l0) {
            v = rf_state_blend_px(
                v, l0->tab + (size_t)st0[x - x0] * RF_STATE_TABLE_BYTES);
        }
        if (l1) {
            v = rf_state_blend_px(
                v, l1->tab + (size_t)st1[x - x0] * RF_STATE_TABLE_BYTES);
        }
        v = rf_sway_vig_px(f, vrow[x >> 1], v);
        row[x] = v;
    }
}

bool render_fast_sway_overlay_available(const render_ctx_t *ctx)
{
    const struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || ctx->coverage_mode || fast->rest_pass ||
        fast->suppress || fast->bake) {
        return false;
    }
    if (fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W || !fast->target ||
        ((uintptr_t)fast->target & 3u) != 0u) {
        return false;
    }
    const rf_state_map_t *gm = &fast->glint_map;
    if (!gm->valid || !gm->wide || gm->w != APP_RENDER_W || gm->h != APP_RENDER_H ||
        !gm->map || !gm->table || !gm->states || !gm->state_count) {
        return false;
    }
    const rf_state_map_t *vm = &fast->vig_map;
    if (!vm->valid || vm->wide || vm->w != APP_RENDER_W / 2 ||
        vm->h != APP_RENDER_H / 2 || !vm->map || !vm->table16 || !vm->states ||
        !vm->state_count || vm->table_states != vm->state_count || vm->rare_count ||
        fast->vig_w != APP_RENDER_W / 2 || fast->vig_h != APP_RENDER_H / 2) {
        return false;
    }
    return true;
}

void render_fast_sway_sheen_begin(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return;
    fast->sway_sheen_capture = true;
    fast->sway_capture_failed = false;
    fast->rest_sheen_pending_count = 0;
}

static void rf_sway_fuse_init(struct render_fast *fast, rf_sway_fuse_t *f,
                              uint8_t glint_ta, const rf_fast_vig_t *vig)
{
    const rf_state_map_t *gm = &fast->glint_map;
    const rf_state_map_t *vm = &fast->vig_map;
    memset(f, 0, sizeof(*f));
    f->gm = gm;
    f->gmap = (const uint16_t *)gm->map;
    f->gtable0 = gm->table_id0 ? gm->table_id0 : gm->table;
    f->gstates = gm->states;
    f->grare_packed = gm->rare_packed_all;
    f->gstate_count = gm->state_count;
    f->gtable_states = rf_state_table_cap(gm);
    f->grare_all = gm->rare_all;
    f->gta = glint_ta;
    f->glint_on = glint_ta != 0;
    f->vmap = vig->map;
    f->vtable = vig->table;
    f->vflags = vm->state_flags;
    f->vstate_count = vm->state_count;
}

static void rf_sway_overlay_apply(struct render_fast *fast, uint16_t *target,
                                  uint8_t glint_ta, const rf_fast_vig_t *vig,
                                  int np, const rf_fast_layer_t *layers)
{
    rf_sway_fuse_t f;
    rf_sway_fuse_init(fast, &f, glint_ta, vig);
    int cur[2] = {0, 0};
    typedef struct {
        int x0, x1;
        const uint8_t *st;
        const rf_fast_layer_t *layer;
    } rf_rowspan_t;
    rf_rowspan_t spans[16];
    for (int y = 0; y < APP_RENDER_H; ++y) {
        uint16_t *row = target + (size_t)y * (size_t)APP_RENDER_W;
        int nsp = 0;
        for (int l = 0; l < np; ++l) {
            const rf_sheen_table_t *t = layers[l].t;
            const int sy = layers[l].shift_y, sx = layers[l].shift_x;
            while (cur[l] < (int)t->span_count &&
                   (int)t->spans[cur[l]].y + sy < y) {
                ++cur[l];
            }
            while (cur[l] < (int)t->span_count &&
                   (int)t->spans[cur[l]].y + sy == y) {
                const rf_sheen_span_t *sp = &t->spans[cur[l]++];
                const int xs = (int)sp->x0 + sx;
                const int xe = xs + (int)sp->count;
                const int cs = xs < 0 ? 0 : xs;
                const int ce = xe > APP_RENDER_W ? APP_RENDER_W : xe;
                if (cs < ce && nsp < 16) {
                    spans[nsp].x0 = cs;
                    spans[nsp].x1 = ce;
                    spans[nsp].st = t->state + sp->off + (uint32_t)(cs - xs);
                    spans[nsp].layer = &layers[l];
                    ++nsp;
                }
            }
        }
        if (!nsp) {
            rf_sway_fuse_plain(&f, row, y, 0, APP_RENDER_W);
            continue;
        }
        int bounds[34];
        int nb = 0;
        bounds[nb++] = 0;
        bounds[nb++] = APP_RENDER_W;
        for (int i = 0; i < nsp; ++i) {
            bounds[nb++] = spans[i].x0;
            bounds[nb++] = spans[i].x1;
        }
        for (int i = 1; i < nb; ++i) {
            const int key = bounds[i];
            int j = i - 1;
            while (j >= 0 && bounds[j] > key) {
                bounds[j + 1] = bounds[j];
                --j;
            }
            bounds[j + 1] = key;
        }
        int a = bounds[0];
        for (int bi = 1; bi < nb; ++bi) {
            const int b = bounds[bi];
            if (b <= a) continue;
            const rf_fast_layer_t *al0 = NULL, *al1 = NULL;
            const uint8_t *st0 = NULL, *st1 = NULL;
            for (int j = 0; j < nsp; ++j) {
                if (spans[j].x0 <= a && a < spans[j].x1) {
                    const uint8_t *sp_st =
                        spans[j].st + (uint32_t)(a - spans[j].x0);
                    if (spans[j].layer == &layers[0]) {
                        al0 = spans[j].layer;
                        st0 = sp_st;
                    } else if (np > 1 && spans[j].layer == &layers[1]) {
                        al1 = spans[j].layer;
                        st1 = sp_st;
                    }
                }
            }
            if (!al0 && !al1) {
                rf_sway_fuse_plain(&f, row, y, a, b);
            } else {
                rf_sway_fuse_sheen(&f, row, y, a, b, al0, st0, al1, st1);
            }
            a = b;
        }
    }
}

/* ---------------- Round-6 full fused sway pass ----------------
 * One 480x480 write pass composes pose+soft, glints, sheen and vignette in
 * exact Engine order. Canonical petal blits are captured separately and only
 * the few petal-covered pixels are recomputed and patched in row order, so
 * non-petal pixels never get a second full-screen read-modify-write. */

typedef struct {
    bool identity;
    bool fast_pose;
    int sw, sh;
    int fx0, fy0, atlas_w;
    const uint16_t *srcbase;
    const uint16_t *src_base0; /* srcbase + (fy0 * atlas_w + fx0) */
    const uint8_t *soft_map;
    const uint16_t *const *soft_ptrs; /* [256], identity at 0 / no-op states */
    int soft_w;
    int16_t xmap[APP_RENDER_W];
    rf_sample_step_t ystep;
    const uint16_t *id_row;
    int32_t Aq, Bq, Cq, Dq, Eq, Fq;
    int32_t margin, maxx, maxy;
    float dest_x, dest_y, ox, oy, kf, cs, sn, swf, shf;
    const rf_atlas_t *atlas;
    const rf_frame_t *fr;
    uint16_t bg_px;
} rf_sway_full_pose_t;

typedef struct {
    const uint16_t *const *vig_ptrs;  /* [256], NULL for inactive/identity */
    const uint16_t *gmap;
    const uint32_t *grare_packed;
    const uint8_t *gtable0; /* identity at id 0, then table_states entries */
    const uint8_t *vmap;
    uint32_t gtable_states; /* effective runtime glint table cap */
    unsigned gta;
    bool glint_on;
    bool vig_on;
} rf_sway_hot_t;

typedef struct {
    int x0, x1;
    const uint8_t *st;
    const rf_fast_layer_t *layer;
} rf_sway_sheen_rowspan_t;

typedef struct {
    int x0, x1;
    const uint16_t *rgb;
    const uint8_t *alpha;
    const rf_petal_table_t *tab;
    unsigned ta;
} rf_sway_petal_rowspan_t;

/* Glint blend for the fused sway hot path: id 0 and table states up to the
 * effective cap share one contiguous lookup (entry 0 is the identity table,
 * so transparent and no-op states need no branch); ids above the cap use one
 * 4-byte aligned dense rare entry with exact direct-quotient arithmetic. */
static inline __attribute__((always_inline)) unsigned rf_sway_glint_hot_px(
    const uint8_t *gtable0, const uint32_t *grare_packed,
    uint32_t gcap, unsigned gta, uint32_t id, unsigned v)
{
    if (__builtin_expect(id <= gcap, 1)) {
        return rf_state_blend_px(
            v, gtable0 + (size_t)id * RF_STATE_TABLE_BYTES);
    }
    return rf_blend_white_packed_a(v, grare_packed[id - 1u], gta);
}

static inline unsigned rf_full_frac_safe_v(int32_t v)
{
    return (((uint32_t)v & 0xFFFFFu) - 0x1000u <= 0xFE000u) ? 1u : 0u;
}

/* Exact per-row pair safety map for the rotated fast pose. A coordinate is
 * safe when its low 20 fractional bits are inside [4096, 2^20-4096]. The
 * affine sequence row_base + step*x modulo 2^20 hits the two tiny unsafe
 * windows only near multiples of 2^20, so we solve each crossing interval
 * once per row instead of checking four coordinates on every pixel pair. */
#define RF_FULL_FRAC_M (1 << 20)
#define RF_FULL_FRAC_SAFE (1 << 12)
#define RF_FULL_FRAC_HALF ((RF_FULL_FRAC_SAFE) - 1)

static inline int32_t rf_full_div_floor(int32_t a, int32_t b)
{
    int32_t q = a / b;
    const int32_t r = a - q * b;
    if (r < 0) --q;
    return q;
}

static inline int32_t rf_full_div_ceil(int32_t a, int32_t b)
{
    int32_t q = a / b;
    const int32_t r = a - q * b;
    if (r > 0) ++q;
    return q;
}

static inline void rf_full_mark_unsafe_bit(uint64_t unsafe[8], int x)
{
    unsafe[x >> 6] |= 1ull << (x & 63);
}

static void rf_full_mark_unsafe_pairs(uint64_t unsafe[8], int32_t step,
                                      int32_t base_full)
{
    int32_t delta = (int32_t)((uint32_t)step & (uint32_t)(RF_FULL_FRAC_M - 1));
    if (delta > RF_FULL_FRAC_M / 2) delta -= RF_FULL_FRAC_M;
    const int32_t base =
        (int32_t)((uint32_t)base_full & (uint32_t)(RF_FULL_FRAC_M - 1));
    if (!delta) {
        if (base < (int32_t)RF_FULL_FRAC_SAFE ||
            base > RF_FULL_FRAC_M - (int32_t)RF_FULL_FRAC_SAFE) {
            for (int x = 0; x < APP_RENDER_W; ++x) {
                rf_full_mark_unsafe_bit(unsafe, x);
            }
        }
        return;
    }
    int32_t ymin = base, ymax = base;
    if (delta > 0) ymax += delta * (APP_RENDER_W - 1);
    else ymin += delta * (APP_RENDER_W - 1);
    const int32_t half = RF_FULL_FRAC_HALF;
    const int32_t k0 = rf_full_div_ceil(ymin - half, RF_FULL_FRAC_M);
    const int32_t k1 = rf_full_div_floor(ymax + half, RF_FULL_FRAC_M);
    const int32_t d = delta > 0 ? delta : -delta;
    if (d > half) {
        /* The unsafe window is narrower than one source step: solve the first
         * crossing once, then advance its quotient/remainder by M/d without
         * any additional divides (Bresenham). */
        const int32_t A = delta > 0 ? k0 * RF_FULL_FRAC_M - base
                                    : base - k0 * RF_FULL_FRAC_M;
        int32_t q = rf_full_div_floor(A, d);
        int32_t rem = A - q * d;
        const int32_t mq = RF_FULL_FRAC_M / d;
        const int32_t mr = RF_FULL_FRAC_M - mq * d;
        for (int32_t k = k0; k <= k1; ++k) {
            int32_t lo = q + (rem > half ? 1 : 0);
            int32_t hi = q + (rem + half >= d ? 1 : 0);
            if (lo < 0) lo = 0;
            if (hi >= APP_RENDER_W) hi = APP_RENDER_W - 1;
            if (lo <= hi) {
                for (int x = lo; x <= hi; ++x) rf_full_mark_unsafe_bit(unsafe, x);
            }
            if (delta > 0) {
                q += mq;
                rem += mr;
                if (rem >= d) {
                    rem -= d;
                    ++q;
                }
            } else {
                q -= mq;
                if (rem < mr) {
                    rem += d - mr;
                    --q;
                } else {
                    rem -= mr;
                }
            }
        }
        return;
    }
    for (int32_t k = k0; k <= k1; ++k) {
        const int32_t km = k * RF_FULL_FRAC_M;
        int32_t lo, hi;
        if (delta > 0) {
            lo = rf_full_div_ceil(km - half - base, delta);
            hi = rf_full_div_floor(km + half - base, delta);
        } else {
            lo = rf_full_div_ceil(base - km - half, d);
            hi = rf_full_div_floor(base - km + half, d);
        }
        if (lo < 0) lo = 0;
        if (hi >= APP_RENDER_W) hi = APP_RENDER_W - 1;
        if (lo <= hi) {
            for (int x = lo; x <= hi; ++x) rf_full_mark_unsafe_bit(unsafe, x);
        }
    }
}

static void rf_full_build_unsafe_pairs(const rf_sway_full_pose_t *p, int32_t ax0,
                                       int32_t ay0, uint64_t unsafe[8])
{
    memset(unsafe, 0, 8 * sizeof(uint64_t));
    rf_full_mark_unsafe_pairs(unsafe, p->Aq, ax0);
    rf_full_mark_unsafe_pairs(unsafe, p->Dq, ay0);
}

/* Cold raw-pixel fallback: keep IEEE float pose mapping out of the hot loops.
 * Soft is applied by the caller through its pointer table so the slow helper
 * returns the unblended pose pixel (soft_states = 0). */
static __attribute__((noinline)) unsigned rf_full_pose_slow_px(
    const rf_sway_full_pose_t *p, int x, int y)
{
    return (unsigned)rf_pose_pixel_exact(p->atlas, p->fr, p->dest_x, p->dest_y,
                                         p->ox, p->oy, p->kf, p->cs, p->sn, p->swf,
                                         p->shf, x, y, p->bg_px, NULL, 0u, 0u);
}

static inline __attribute__((always_inline)) unsigned rf_full_pose_rot_fast_raw(
    const rf_sway_full_pose_t *p, int x, int y, int32_t ax, int32_t ay)
{
    if (__builtin_expect(rf_full_frac_safe_v(ax) & rf_full_frac_safe_v(ay), 1)) {
        return p->src_base0[(size_t)(ay >> 20) * (size_t)p->atlas_w +
                            (size_t)(ax >> 20)];
    }
    return rf_full_pose_slow_px(p, x, y);
}

static inline __attribute__((always_inline)) unsigned
rf_full_pose_rot_fast_raw_cached(const rf_sway_full_pose_t *p, int x, int y,
                                 int32_t ax, int32_t ay, int *prev_sy,
                                 const uint16_t **srow)
{
    if (__builtin_expect(rf_full_frac_safe_v(ax) & rf_full_frac_safe_v(ay), 1)) {
        const int sy = ay >> 20;
        if (__builtin_expect(sy != *prev_sy, 0)) {
            *prev_sy = sy;
            *srow = p->src_base0 + (size_t)sy * (size_t)p->atlas_w;
        }
        return (*srow)[ax >> 20];
    }
    return rf_full_pose_slow_px(p, x, y);
}

static inline __attribute__((always_inline)) unsigned rf_full_pose_rot_generic_raw(
    const rf_sway_full_pose_t *p, int x, int y, int32_t ax, int32_t ay)
{
    if (rf_pose_fixed_safe(ax, p->maxx, p->margin) &&
        rf_pose_fixed_safe(ay, p->maxy, p->margin)) {
        return p->src_base0[(size_t)(ay >> 20) * (size_t)p->atlas_w +
                            (size_t)(ax >> 20)];
    }
    return rf_full_pose_slow_px(p, x, y);
}

/* Boundary pixels (odd starts/ends of sheen row segments) are rare; keep
 * them in one outlined helper so the pair loops stay small and hot. */
static __attribute__((noinline)) unsigned rf_full_single_apply(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, int y, int x,
    unsigned v, const rf_fast_layer_t *l0, const uint8_t *st0,
    const rf_fast_layer_t *l1, const uint8_t *st1, int k)
{
    const uint16_t *stab =
        p->soft_ptrs[p->soft_map[(size_t)(y >> 1) * (size_t)p->soft_w +
                                 (size_t)(x >> 1)]];
    if (stab) v = rf_state_blend_px16(v, stab);
    if (h->glint_on) {
        const uint32_t gid =
            h->gmap[(size_t)y * (size_t)APP_RENDER_W + (size_t)x];
        v = rf_sway_glint_hot_px(h->gtable0, h->grare_packed,
                                 h->gtable_states, h->gta, gid, v);
    }
    if (l0) {
        v = rf_state_blend_px(
            v, l0->tab + (size_t)st0[k] * RF_STATE_TABLE_BYTES);
    }
    if (l1) {
        v = rf_state_blend_px(
            v, l1->tab + (size_t)st1[k] * RF_STATE_TABLE_BYTES);
    }
    if (h->vig_on) {
        const uint16_t *vtab =
            h->vig_ptrs[h->vmap[(size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2) +
                                (size_t)(x >> 1)]];
        if (vtab) v = rf_state_blend_px16(v, vtab);
    }
    return v;
}

static __attribute__((noinline)) void rf_full_plain_identity(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, uint16_t *restrict row,
    int y, int x0, int x1)
{
    const int16_t *const xmap = p->xmap;
    const uint16_t *const srow = p->id_row;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = h->gtable_states;
    const unsigned gta = h->gta;
    const bool glint_on = h->glint_on;
    const bool vig_on = h->vig_on;
    int x = x0;
    if ((x & 1) && x < x1) {
        unsigned v = srow[xmap[x]];
        row[x] = rf_full_single_apply(p, h, y, x, v, NULL, NULL, NULL, NULL, 0);
        ++x;
    }
    for (; x + 1 < x1; x += 2) {
        const uint32_t sid = mrow[x >> 1];
        unsigned v0 = srow[xmap[x]];
        unsigned v1 = srow[xmap[x + 1]];
        const uint16_t *stab = soft[sid];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        if (glint_on) {
            uint32_t gids;
            memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
            v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
            v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        }
        if (vig_on) {
            const uint16_t *vtab = vig[vrow[x >> 1]];
            if (vtab) {
                v0 = rf_state_blend_px16(v0, vtab);
                v1 = rf_state_blend_px16(v1, vtab);
            }
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
    }
    if (x < x1) {
        unsigned v = srow[xmap[x]];
        row[x] = rf_full_single_apply(p, h, y, x, v, NULL, NULL, NULL, NULL, 0);
    }
}

static __attribute__((noinline)) void rf_full_plain_rot_fast(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, uint16_t *restrict row,
    int y, int x0, int x1, int32_t ax0, int32_t ay0)
{
    const int32_t Aq = p->Aq, Dq = p->Dq;
    const uint16_t *const src = p->src_base0;
    const int aw = p->atlas_w;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = h->gtable_states;
    const unsigned gta = h->gta;
    const bool glint_on = h->glint_on;
    const bool vig_on = h->vig_on;
    int32_t ax = ax0, ay = ay0;
    int x = x0;
    if ((x & 1) && x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, NULL, NULL, NULL, NULL, 0);
        ++x;
        ax += Aq;
        ay += Dq;
    }
    int prev_sy = ay >> 20;
    const uint16_t *srow = src + (size_t)prev_sy * (size_t)aw;
    for (; x + 1 < x1; x += 2) {
        const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
        const int sy0 = ay >> 20;
        if (__builtin_expect(sy0 != prev_sy, 0)) {
            prev_sy = sy0;
            srow = src + (size_t)sy0 * (size_t)aw;
        }
        unsigned v0 = srow[ax >> 20];
        const int sy1 = ay1 >> 20;
        unsigned v1;
        if (__builtin_expect(sy1 == prev_sy, 1)) {
            v1 = srow[ax1 >> 20];
        } else {
            v1 = src[(size_t)sy1 * (size_t)aw + (size_t)(ax1 >> 20)];
        }
        const uint32_t sid = mrow[x >> 1];
        const uint16_t *stab = soft[sid];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        if (glint_on) {
            uint32_t gids;
            memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
            v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
            v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        }
        if (vig_on) {
            const uint16_t *vtab = vig[vrow[x >> 1]];
            if (vtab) {
                v0 = rf_state_blend_px16(v0, vtab);
                v1 = rf_state_blend_px16(v1, vtab);
            }
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
        ax += 2 * Aq;
        ay += 2 * Dq;
    }
    if (x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, NULL, NULL, NULL, NULL, 0);
    }
}

static __attribute__((noinline)) void rf_full_plain_rot_fast_hot(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, uint16_t *restrict row,
    int y, int x0, int x1, int32_t ax0, int32_t ay0)
{
    const int32_t Aq = p->Aq, Dq = p->Dq;
    const uint16_t *const src = p->src_base0;
    const int aw = p->atlas_w;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = (uint32_t)RF_GLINT_TABLE_STATES;
    const unsigned gta = h->gta;
    int32_t ax = ax0, ay = ay0;
    int x = x0;
    if ((x & 1) && x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, NULL, NULL, NULL, NULL, 0);
        ++x;
        ax += Aq;
        ay += Dq;
    }
    int prev_sy = ay >> 20;
    const uint16_t *srow = src + (size_t)prev_sy * (size_t)aw;
    for (; x + 1 < x1; x += 2) {
        const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
        const int sy0 = ay >> 20;
        if (__builtin_expect(sy0 != prev_sy, 0)) {
            prev_sy = sy0;
            srow = src + (size_t)sy0 * (size_t)aw;
        }
        unsigned v0 = srow[ax >> 20];
        const int sy1 = ay1 >> 20;
        unsigned v1;
        if (__builtin_expect(sy1 == prev_sy, 1)) {
            v1 = srow[ax1 >> 20];
        } else {
            v1 = src[(size_t)sy1 * (size_t)aw + (size_t)(ax1 >> 20)];
        }
        const uint16_t *stab = soft[mrow[x >> 1]];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        uint32_t gids;
        memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
        v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
        v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        const uint16_t *vtab = vig[vrow[x >> 1]];
        if (vtab) {
            v0 = rf_state_blend_px16(v0, vtab);
            v1 = rf_state_blend_px16(v1, vtab);
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
        ax += 2 * Aq;
        ay += 2 * Dq;
    }
    if (x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, NULL, NULL, NULL, NULL, 0);
    }
}

static __attribute__((noinline)) void rf_full_plain_rot_generic(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, uint16_t *restrict row,
    int y, int x0, int x1, int32_t ax0, int32_t ay0)
{
    const int32_t Aq = p->Aq, Dq = p->Dq;
    const uint16_t *const src = p->src_base0;
    const int aw = p->atlas_w;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = h->gtable_states;
    const unsigned gta = h->gta;
    const bool glint_on = h->glint_on;
    const bool vig_on = h->vig_on;
    const int32_t margin = p->margin, maxx = p->maxx, maxy = p->maxy;
    int32_t ax = ax0, ay = ay0;
    int x = x0;
    if ((x & 1) && x < x1) {
        unsigned v = rf_full_pose_rot_generic_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, NULL, NULL, NULL, NULL, 0);
        ++x;
        ax += Aq;
        ay += Dq;
    }
    for (; x + 1 < x1; x += 2) {
        const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
        unsigned v0, v1;
        if (rf_pose_fixed_safe(ax, maxx, margin) &&
            rf_pose_fixed_safe(ay, maxy, margin) &&
            rf_pose_fixed_safe(ax1, maxx, margin) &&
            rf_pose_fixed_safe(ay1, maxy, margin)) {
            v0 = src[(size_t)(ay >> 20) * (size_t)aw + (size_t)(ax >> 20)];
            v1 = src[(size_t)(ay1 >> 20) * (size_t)aw + (size_t)(ax1 >> 20)];
        } else {
            v0 = rf_full_pose_slow_px(p, x, y);
            v1 = rf_full_pose_slow_px(p, x + 1, y);
        }
        const uint32_t sid = mrow[x >> 1];
        const uint16_t *stab = soft[sid];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        if (glint_on) {
            uint32_t gids;
            memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
            v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
            v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        }
        if (vig_on) {
            const uint16_t *vtab = vig[vrow[x >> 1]];
            if (vtab) {
                v0 = rf_state_blend_px16(v0, vtab);
                v1 = rf_state_blend_px16(v1, vtab);
            }
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
        ax += 2 * Aq;
        ay += 2 * Dq;
    }
    if (x < x1) {
        unsigned v = rf_full_pose_rot_generic_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, NULL, NULL, NULL, NULL, 0);
    }
}

static __attribute__((noinline)) void rf_full_sheen_identity(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, uint16_t *restrict row,
    int y, int x0, int x1, const rf_fast_layer_t *l0, const uint8_t *st0,
    const rf_fast_layer_t *l1, const uint8_t *st1)
{
    const int16_t *const xmap = p->xmap;
    const uint16_t *const srow = p->id_row;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = h->gtable_states;
    const unsigned gta = h->gta;
    const bool glint_on = h->glint_on;
    const bool vig_on = h->vig_on;
    int x = x0, k = 0;
    if ((x & 1) && x < x1) {
        unsigned v = srow[xmap[x]];
        row[x] = rf_full_single_apply(p, h, y, x, v, l0, st0, l1, st1, k);
        ++x;
        ++k;
    }
    for (; x + 1 < x1; x += 2, k += 2) {
        const uint32_t sid = mrow[x >> 1];
        unsigned v0 = srow[xmap[x]];
        unsigned v1 = srow[xmap[x + 1]];
        const uint16_t *stab = soft[sid];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        if (glint_on) {
            uint32_t gids;
            memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
            v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
            v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        }
        if (l0) {
            v0 = rf_state_blend_px(
                v0, l0->tab + (size_t)st0[k] * RF_STATE_TABLE_BYTES);
            v1 = rf_state_blend_px(
                v1, l0->tab + (size_t)st0[k + 1] * RF_STATE_TABLE_BYTES);
        }
        if (l1) {
            v0 = rf_state_blend_px(
                v0, l1->tab + (size_t)st1[k] * RF_STATE_TABLE_BYTES);
            v1 = rf_state_blend_px(
                v1, l1->tab + (size_t)st1[k + 1] * RF_STATE_TABLE_BYTES);
        }
        if (vig_on) {
            const uint16_t *vtab = vig[vrow[x >> 1]];
            if (vtab) {
                v0 = rf_state_blend_px16(v0, vtab);
                v1 = rf_state_blend_px16(v1, vtab);
            }
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
    }
    if (x < x1) {
        unsigned v = srow[xmap[x]];
        row[x] = rf_full_single_apply(p, h, y, x, v, l0, st0, l1, st1, k);
    }
}

static __attribute__((noinline)) void rf_full_sheen_rot_fast(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, uint16_t *restrict row,
    int y, int x0, int x1, int32_t ax0, int32_t ay0,
    const rf_fast_layer_t *l0, const uint8_t *st0,
    const rf_fast_layer_t *l1, const uint8_t *st1)
{
    const int32_t Aq = p->Aq, Dq = p->Dq;
    const uint16_t *const src = p->src_base0;
    const int aw = p->atlas_w;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = h->gtable_states;
    const unsigned gta = h->gta;
    const bool glint_on = h->glint_on;
    const bool vig_on = h->vig_on;
    int32_t ax = ax0, ay = ay0;
    int x = x0, k = 0;
    if ((x & 1) && x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, l0, st0, l1, st1, k);
        ++x;
        ++k;
        ax += Aq;
        ay += Dq;
    }
    int prev_sy = ay >> 20;
    const uint16_t *srow = src + (size_t)prev_sy * (size_t)aw;
    for (; x + 1 < x1; x += 2, k += 2) {
        const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
        const int sy0 = ay >> 20;
        if (__builtin_expect(sy0 != prev_sy, 0)) {
            prev_sy = sy0;
            srow = src + (size_t)sy0 * (size_t)aw;
        }
        unsigned v0 = srow[ax >> 20];
        const int sy1 = ay1 >> 20;
        unsigned v1;
        if (__builtin_expect(sy1 == prev_sy, 1)) {
            v1 = srow[ax1 >> 20];
        } else {
            v1 = src[(size_t)sy1 * (size_t)aw + (size_t)(ax1 >> 20)];
        }
        const uint32_t sid = mrow[x >> 1];
        const uint16_t *stab = soft[sid];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        if (glint_on) {
            uint32_t gids;
            memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
            v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
            v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        }
        if (l0) {
            v0 = rf_state_blend_px(
                v0, l0->tab + (size_t)st0[k] * RF_STATE_TABLE_BYTES);
            v1 = rf_state_blend_px(
                v1, l0->tab + (size_t)st0[k + 1] * RF_STATE_TABLE_BYTES);
        }
        if (l1) {
            v0 = rf_state_blend_px(
                v0, l1->tab + (size_t)st1[k] * RF_STATE_TABLE_BYTES);
            v1 = rf_state_blend_px(
                v1, l1->tab + (size_t)st1[k + 1] * RF_STATE_TABLE_BYTES);
        }
        if (vig_on) {
            const uint16_t *vtab = vig[vrow[x >> 1]];
            if (vtab) {
                v0 = rf_state_blend_px16(v0, vtab);
                v1 = rf_state_blend_px16(v1, vtab);
            }
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
        ax += 2 * Aq;
        ay += 2 * Dq;
    }
    if (x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, l0, st0, l1, st1, k);
    }
}

static __attribute__((noinline)) void rf_full_sheen_rot_fast_hot(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, uint16_t *restrict row,
    int y, int x0, int x1, int32_t ax0, int32_t ay0,
    const rf_fast_layer_t *l0, const uint8_t *st0,
    const rf_fast_layer_t *l1, const uint8_t *st1)
{
    const int32_t Aq = p->Aq, Dq = p->Dq;
    const uint16_t *const src = p->src_base0;
    const int aw = p->atlas_w;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = (uint32_t)RF_GLINT_TABLE_STATES;
    const unsigned gta = h->gta;
    /* The fused finish only dispatches this kernel when both sheen layers are
     * active on the segment; hoist their table bases and drop per-pair tests. */
    const uint8_t *const tab0 = l0->tab;
    const uint8_t *const tab1 = l1->tab;
    int32_t ax = ax0, ay = ay0;
    int x = x0, k = 0;
    if ((x & 1) && x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, l0, st0, l1, st1, k);
        ++x;
        ++k;
        ax += Aq;
        ay += Dq;
    }
    int prev_sy = ay >> 20;
    const uint16_t *srow = src + (size_t)prev_sy * (size_t)aw;
    for (; x + 1 < x1; x += 2, k += 2) {
        const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
        const int sy0 = ay >> 20;
        if (__builtin_expect(sy0 != prev_sy, 0)) {
            prev_sy = sy0;
            srow = src + (size_t)sy0 * (size_t)aw;
        }
        unsigned v0 = srow[ax >> 20];
        const int sy1 = ay1 >> 20;
        unsigned v1;
        if (__builtin_expect(sy1 == prev_sy, 1)) {
            v1 = srow[ax1 >> 20];
        } else {
            v1 = src[(size_t)sy1 * (size_t)aw + (size_t)(ax1 >> 20)];
        }
        const uint16_t *stab = soft[mrow[x >> 1]];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        uint32_t gids;
        memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
        v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
        v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        v0 = rf_state_blend_px(
            v0, tab0 + (size_t)st0[k] * RF_STATE_TABLE_BYTES);
        v1 = rf_state_blend_px(
            v1, tab0 + (size_t)st0[k + 1] * RF_STATE_TABLE_BYTES);
        v0 = rf_state_blend_px(
            v0, tab1 + (size_t)st1[k] * RF_STATE_TABLE_BYTES);
        v1 = rf_state_blend_px(
            v1, tab1 + (size_t)st1[k + 1] * RF_STATE_TABLE_BYTES);
        const uint16_t *vtab = vig[vrow[x >> 1]];
        if (vtab) {
            v0 = rf_state_blend_px16(v0, vtab);
            v1 = rf_state_blend_px16(v1, vtab);
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
        ax += 2 * Aq;
        ay += 2 * Dq;
    }
    if (x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, l0, st0, l1, st1, k);
    }
}

static __attribute__((noinline)) void rf_full_sheen_rot_fast_hot1(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h,
    uint16_t *restrict row, int y, int x0, int x1, int32_t ax0, int32_t ay0,
    const rf_fast_layer_t *layer, const uint8_t *st)
{
    const int32_t Aq = p->Aq, Dq = p->Dq;
    const uint16_t *const src = p->src_base0;
    const int aw = p->atlas_w;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = (uint32_t)RF_GLINT_TABLE_STATES;
    const unsigned gta = h->gta;
    const uint8_t *const ltab = layer->tab;
    int32_t ax = ax0, ay = ay0;
    int x = x0, k = 0;
    if ((x & 1) && x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, layer, st, NULL, NULL, k);
        ++x;
        ++k;
        ax += Aq;
        ay += Dq;
    }
    int prev_sy = ay >> 20;
    const uint16_t *srow = src + (size_t)prev_sy * (size_t)aw;
    for (; x + 1 < x1; x += 2, k += 2) {
        const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
        const int sy0 = ay >> 20;
        if (__builtin_expect(sy0 != prev_sy, 0)) {
            prev_sy = sy0;
            srow = src + (size_t)sy0 * (size_t)aw;
        }
        unsigned v0 = srow[ax >> 20];
        const int sy1 = ay1 >> 20;
        unsigned v1;
        if (__builtin_expect(sy1 == prev_sy, 1)) {
            v1 = srow[ax1 >> 20];
        } else {
            v1 = src[(size_t)sy1 * (size_t)aw + (size_t)(ax1 >> 20)];
        }
        const uint16_t *stab = soft[mrow[x >> 1]];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        uint32_t gids;
        memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
        v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
        v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        v0 = rf_state_blend_px(
            v0, ltab + (size_t)st[k] * RF_STATE_TABLE_BYTES);
        v1 = rf_state_blend_px(
            v1, ltab + (size_t)st[k + 1] * RF_STATE_TABLE_BYTES);
        const uint16_t *vtab = vig[vrow[x >> 1]];
        if (vtab) {
            v0 = rf_state_blend_px16(v0, vtab);
            v1 = rf_state_blend_px16(v1, vtab);
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
        ax += 2 * Aq;
        ay += 2 * Dq;
    }
    if (x < x1) {
        unsigned v = rf_full_pose_rot_fast_raw(p, x, y, ax, ay);
        row[x] = rf_full_single_apply(p, h, y, x, v, layer, st, NULL, NULL, k);
    }
}

static __attribute__((noinline)) void rf_full_sheen_rot_generic(
    const rf_sway_full_pose_t *p, const rf_sway_hot_t *h, uint16_t *restrict row,
    int y, int x0, int x1, int32_t ax0, int32_t ay0,
    const rf_fast_layer_t *l0, const uint8_t *st0,
    const rf_fast_layer_t *l1, const uint8_t *st1)
{
    const int32_t Aq = p->Aq, Dq = p->Dq;
    const uint16_t *const src = p->src_base0;
    const int aw = p->atlas_w;
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = h->gtable_states;
    const unsigned gta = h->gta;
    const bool glint_on = h->glint_on;
    const bool vig_on = h->vig_on;
    const int32_t margin = p->margin, maxx = p->maxx, maxy = p->maxy;
    int32_t ax = ax0, ay = ay0;
    int x = x0, k = 0;
    while (x < x1) {
        const bool pair = x + 1 < x1 && !(x & 1);
        if (!pair) {
            unsigned v = rf_full_pose_rot_generic_raw(p, x, y, ax, ay);
            row[x] = rf_full_single_apply(p, h, y, x, v, l0, st0, l1, st1, k);
            ++x;
            ++k;
            ax += Aq;
            ay += Dq;
            continue;
        }
        const int32_t ax1 = ax + Aq, ay1 = ay + Dq;
        unsigned v0, v1;
        if (rf_pose_fixed_safe(ax, maxx, margin) &&
            rf_pose_fixed_safe(ay, maxy, margin) &&
            rf_pose_fixed_safe(ax1, maxx, margin) &&
            rf_pose_fixed_safe(ay1, maxy, margin)) {
            v0 = src[(size_t)(ay >> 20) * (size_t)aw + (size_t)(ax >> 20)];
            v1 = src[(size_t)(ay1 >> 20) * (size_t)aw + (size_t)(ax1 >> 20)];
        } else {
            v0 = rf_full_pose_slow_px(p, x, y);
            v1 = rf_full_pose_slow_px(p, x + 1, y);
        }
        const uint32_t sid = mrow[x >> 1];
        const uint16_t *stab = soft[sid];
        if (stab) {
            v0 = rf_state_blend_px16(v0, stab);
            v1 = rf_state_blend_px16(v1, stab);
        }
        if (glint_on) {
            uint32_t gids;
            memcpy(&gids, __builtin_assume_aligned(grow + x, 4), sizeof(gids));
            v0 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids & 0xffffu, v0);
            v1 = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, gids >> 16, v1);
        }
        if (l0) {
            v0 = rf_state_blend_px(
                v0, l0->tab + (size_t)st0[k] * RF_STATE_TABLE_BYTES);
            v1 = rf_state_blend_px(
                v1, l0->tab + (size_t)st0[k + 1] * RF_STATE_TABLE_BYTES);
        }
        if (l1) {
            v0 = rf_state_blend_px(
                v0, l1->tab + (size_t)st1[k] * RF_STATE_TABLE_BYTES);
            v1 = rf_state_blend_px(
                v1, l1->tab + (size_t)st1[k + 1] * RF_STATE_TABLE_BYTES);
        }
        if (vig_on) {
            const uint16_t *vtab = vig[vrow[x >> 1]];
            if (vtab) {
                v0 = rf_state_blend_px16(v0, vtab);
                v1 = rf_state_blend_px16(v1, vtab);
            }
        }
        const uint32_t out = (uint32_t)v0 | ((uint32_t)v1 << 16);
        memcpy(row + x, &out, sizeof(out));
        x += 2;
        k += 2;
        ax += 2 * Aq;
        ay += 2 * Dq;
    }
}

static void rf_full_patch_petals(const rf_sway_full_pose_t *p,
                                 const rf_sway_hot_t *h, uint16_t *row, int y,
                                 const rf_sway_petal_rowspan_t *pspans, int nps,
                                 const rf_sway_sheen_rowspan_t *sspans, int nss,
                                 int32_t row_ax0, int32_t row_ay0)
{
    if (nps <= 0) return;
    /* Partition the row into segments where the active petal set is constant.
     * This visits only covered pixels (no 480-slot mask array or empty-gap
     * scan) while keeping the exact ascending-x, ascending-span blend order. */
    int bounds[2 * 64 + 2 * 16];
    int nb = 0;
    for (int i = 0; i < nps; ++i) {
        bounds[nb++] = pspans[i].x0;
        bounds[nb++] = pspans[i].x1;
    }
    /* Split on sheen boundaries too so each petal segment has a constant
     * active sheen set; the per-pixel loop below then skips the old
     * all-spans bounds scan. */
    for (int j = 0; j < nss; ++j) {
        bounds[nb++] = sspans[j].x0;
        bounds[nb++] = sspans[j].x1;
    }
    for (int i = 1; i < nb; ++i) {
        const int key = bounds[i];
        int j = i - 1;
        while (j >= 0 && bounds[j] > key) {
            bounds[j + 1] = bounds[j];
            --j;
        }
        bounds[j + 1] = key;
    }
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    const uint16_t *const *const soft = p->soft_ptrs;
    const uint16_t *const *const vig = h->vig_ptrs;
    const uint8_t *const gtable0 = h->gtable0;
    const uint32_t *const grare_packed = h->grare_packed;
    const uint32_t gts = h->gtable_states;
    const unsigned gta = h->gta;
    const bool glint_on = h->glint_on;
    const bool vig_on = h->vig_on;
    const int32_t Aq = p->Aq, Dq = p->Dq;
    int prev_sy = INT32_MIN;
    const uint16_t *srow = NULL;
    int a = bounds[0];
    for (int bi = 1; bi < nb; ++bi) {
        const int b = bounds[bi];
        if (b <= a) continue;
        uint64_t mask = 0;
        for (int i = 0; i < nps; ++i) {
            if (pspans[i].x0 <= a && a < pspans[i].x1) {
                mask |= 1ull << i;
            }
        }
        if (mask == 0u) {
            a = b;
            continue;
        }
        const uint8_t *sheen_tab[16];
        const uint8_t *sheen_st[16];
        int nact = 0;
        for (int j = 0; j < nss && nact < 16; ++j) {
            const rf_sway_sheen_rowspan_t *ss = &sspans[j];
            if (ss->x0 <= a && a < ss->x1) {
                sheen_tab[nact] = ss->layer->tab;
                sheen_st[nact] = ss->st + (uint32_t)(a - ss->x0);
                ++nact;
            }
        }
        int32_t ax = row_ax0 + Aq * a;
        int32_t ay = row_ay0 + Dq * a;
        for (int x = a; x < b; ++x, ax += Aq, ay += Dq) {
            unsigned v;
            if (p->identity) {
                v = p->id_row[p->xmap[x]];
            } else if (p->fast_pose) {
                v = rf_full_pose_rot_fast_raw_cached(p, x, y, ax, ay,
                                                     &prev_sy, &srow);
            } else {
                v = rf_full_pose_rot_generic_raw(p, x, y, ax, ay);
            }
            const uint16_t *stab = soft[mrow[x >> 1]];
            if (stab) v = rf_state_blend_px16(v, stab);
            uint64_t m = mask;
            while (m) {
                const int i = __builtin_ctzll(m);
                m &= m - 1u;
                const rf_sway_petal_rowspan_t *sp = &pspans[i];
                const int idx = x - sp->x0;
                const unsigned raw_a = sp->alpha[idx];
                const uint16_t srcp = sp->rgb[idx];
                const rf_petal_table_t *t = sp->tab;
                if (raw_a == 255U && sp->ta == 255U) {
                    v = rf_tint565(srcp, t->tint_r, t->tint_g, t->tint_b);
                } else if (t->tint_r == 255U && t->tint_g == 255U &&
                           t->tint_b == 255U) {
                    v = rf_texture_blend(v, srcp, raw_a, 255U, 255U, 255U,
                                         sp->ta, true);
                } else {
                    v = rf_texture_blend(v, srcp, raw_a, t->tint_r, t->tint_g,
                                         t->tint_b, sp->ta, false);
                }
            }
            if (glint_on) {
                v = rf_sway_glint_hot_px(gtable0, grare_packed, gts, gta, grow[x], v);
            }
            if (nact > 0) {
                const int k = x - a;
                v = rf_state_blend_px(
                    v, sheen_tab[0] + (size_t)sheen_st[0][k] *
                                          RF_STATE_TABLE_BYTES);
                if (nact > 1) {
                    v = rf_state_blend_px(
                        v, sheen_tab[1] + (size_t)sheen_st[1][k] *
                                              RF_STATE_TABLE_BYTES);
                    for (int j = 2; j < nact; ++j) {
                        v = rf_state_blend_px(
                            v, sheen_tab[j] + (size_t)sheen_st[j][k] *
                                                  RF_STATE_TABLE_BYTES);
                    }
                }
            }
            if (vig_on) {
                const uint16_t *vtab = vig[vrow[x >> 1]];
                if (vtab) v = rf_state_blend_px16(v, vtab);
            }
            row[x] = (uint16_t)v;
        }
        a = b;
    }
}

void render_fast_sway_petal_begin(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return;
    fast->sway_petal_capture = true;
    fast->sway_petal_failed = false;
    fast->sway_petal_pending_count = 0;
}

bool render_fast_sway_petal_end(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return false;
    fast->sway_petal_capture = false;
    return !fast->sway_petal_failed;
}

void render_fast_sway_full_abort(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return;
    fast->sway_petal_capture = false;
    fast->sway_petal_failed = false;
    fast->sway_petal_pending_count = 0;
    fast->sway_sheen_capture = false;
    fast->sway_capture_failed = false;
    fast->rest_sheen_pending_count = 0;
}

static void rf_full_correct_unsafe_row(const rf_sway_full_pose_t *p,
                                       const rf_sway_hot_t *h, uint16_t *row,
                                       int y, const uint64_t unsafe[8],
                                       const rf_sway_sheen_rowspan_t *sspans,
                                       int nss)
{
    const uint8_t *const mrow = p->soft_map + (size_t)(y >> 1) * (size_t)p->soft_w;
    const uint16_t *const grow = h->gmap + (size_t)y * (size_t)APP_RENDER_W;
    const uint8_t *const vrow =
        h->vmap + (size_t)(y >> 1) * (size_t)(APP_RENDER_W / 2);
    for (int w = 0; w < 8; ++w) {
        uint64_t bits = unsafe[w];
        while (bits) {
            const int b = __builtin_ctzll(bits);
            bits &= bits - 1u;
            const int x = (w << 6) + b;
            if (x >= APP_RENDER_W) continue;
            unsigned v = rf_full_pose_slow_px(p, x, y);
            const uint16_t *stab = p->soft_ptrs[mrow[x >> 1]];
            if (stab) v = rf_state_blend_px16(v, stab);
            if (h->glint_on) {
                v = rf_sway_glint_hot_px(h->gtable0, h->grare_packed,
                                         h->gtable_states, h->gta, grow[x], v);
            }
            for (int j = 0; j < nss; ++j) {
                const rf_sway_sheen_rowspan_t *ss = &sspans[j];
                if (x < ss->x0 || x >= ss->x1) continue;
                const uint8_t st = ss->st[x - ss->x0];
                v = rf_state_blend_px(
                    v, ss->layer->tab + (size_t)st * RF_STATE_TABLE_BYTES);
            }
            if (h->vig_on) {
                const uint16_t *vtab = h->vig_ptrs[vrow[x >> 1]];
                if (vtab) v = rf_state_blend_px16(v, vtab);
            }
            row[x] = (uint16_t)v;
        }
    }
}

typedef struct {
    uint32_t wall_us;
    uint32_t sheen_us;
    uint32_t patch_us;
} rf_sway_rows_stats_t;

/* Apply the fused sway row loop to rows [y0, y1). Mirrors the canonical
 * Engine order pose+soft -> petal patch -> glint -> sheen -> vignette and is
 * used unchanged by the single-thread path and, on device, by the core-0
 * helper rows. The pose copy keeps the identity row-step cursor local to this
 * range; span cursors fast-forward past rows before y0. */
static void rf_sway_full_rows(const rf_sway_full_pose_t *pose_in,
                              const rf_sway_hot_t *hot, uint16_t *target,
                              int dst_y0, int y0, int y1,
                              const rf_fast_layer_t *layers,
                              int np_sheen_eff,
                              const rf_petal_pending_t *pend,
                              const rf_petal_table_t *const *ptabs, int np_petal,
                              bool glint_hot, rf_sway_rows_stats_t *out)
{
    if (out) memset(out, 0, sizeof(*out));
    if (!target || dst_y0 < 0) return;
    if (y0 < dst_y0) y0 = dst_y0;
    if (y0 < 0) y0 = 0;
    if (y1 > APP_RENDER_H) y1 = APP_RENDER_H;
    if (y0 >= y1) return;
    rf_sway_full_pose_t pose = *pose_in;
    int cur_sheen[2] = {0, 0};
    for (int l = 0; l < np_sheen_eff && l < 2; ++l) {
        const rf_sheen_table_t *t = layers[l].t;
        const int sy = layers[l].shift_y;
        while (cur_sheen[l] < (int)t->span_count &&
               (int)t->spans[cur_sheen[l]].y + sy < y0) {
            ++cur_sheen[l];
        }
    }
    int cur_petal[RF_SWAY_MAX_PETAL_PENDING];
    memset(cur_petal, 0, sizeof(cur_petal));
    for (int d = 0; d < np_petal; ++d) {
        const rf_petal_table_t *t = ptabs[d];
        const int sy = pend[d].shift_y;
        while (cur_petal[d] < (int)t->span_count &&
               (int)t->spans[cur_petal[d]].y + sy < y0) {
            ++cur_petal[d];
        }
    }
    if (pose.identity) {
        for (int y = 0; y < y0; ++y) (void)rf_sample_next(&pose.ystep);
    }
    rf_sway_sheen_rowspan_t sspans[16];
    rf_sway_petal_rowspan_t pspans[64];
    uint64_t unsafe[8];
    const uint64_t t_start = rf_now_us();
    uint64_t sheen_sum = 0, patch_sum = 0;
    for (int y = y0; y < y1; ++y) {
        uint16_t *row = target +
            (size_t)(y - dst_y0) * (size_t)APP_RENDER_W;
        int ns = 0;
        for (int l = 0; l < np_sheen_eff; ++l) {
            const rf_sheen_table_t *t = layers[l].t;
            const int sy = layers[l].shift_y, sx = layers[l].shift_x;
            while (cur_sheen[l] < (int)t->span_count &&
                   (int)t->spans[cur_sheen[l]].y + sy < y) {
                ++cur_sheen[l];
            }
            while (cur_sheen[l] < (int)t->span_count &&
                   (int)t->spans[cur_sheen[l]].y + sy == y) {
                const rf_sheen_span_t *sp = &t->spans[cur_sheen[l]++];
                const int xs = (int)sp->x0 + sx;
                const int xe = xs + (int)sp->count;
                const int cs = xs < 0 ? 0 : xs;
                const int ce = xe > APP_RENDER_W ? APP_RENDER_W : xe;
                if (cs < ce && ns < 16) {
                    sspans[ns].x0 = cs;
                    sspans[ns].x1 = ce;
                    sspans[ns].st =
                        t->state + sp->off + (uint32_t)(cs - xs);
                    sspans[ns].layer = &layers[l];
                    ++ns;
                }
            }
        }
        int np = 0;
        for (int d = 0; d < np_petal; ++d) {
            const rf_petal_table_t *t = ptabs[d];
            const int sy = pend[d].shift_y, sx = pend[d].shift_x;
            while (cur_petal[d] < (int)t->span_count &&
                   (int)t->spans[cur_petal[d]].y + sy < y) {
                ++cur_petal[d];
            }
            while (cur_petal[d] < (int)t->span_count &&
                   (int)t->spans[cur_petal[d]].y + sy == y) {
                const rf_sheen_span_t *sp = &t->spans[cur_petal[d]++];
                const int xs = (int)sp->x0 + sx;
                const int xe = xs + (int)sp->count;
                const int cs = xs < 0 ? 0 : xs;
                const int ce = xe > APP_RENDER_W ? APP_RENDER_W : xe;
                if (cs < ce && np < 64) {
                    pspans[np].x0 = cs;
                    pspans[np].x1 = ce;
                    pspans[np].rgb =
                        t->rgb + sp->off + (uint32_t)(cs - xs);
                    pspans[np].alpha =
                        t->alpha + sp->off + (uint32_t)(cs - xs);
                    pspans[np].tab = t;
                    pspans[np].ta = pend[d].ta;
                    ++np;
                }
            }
        }
        int32_t row_ax0 = 0, row_ay0 = 0;
        if (pose.identity) {
            const int sy = rf_sample_next(&pose.ystep);
            if (sy < 0 || sy >= pose.sh) continue;
            pose.id_row = pose.srcbase +
                (size_t)(pose.fy0 + sy) * (size_t)pose.atlas_w +
                (size_t)pose.fx0;
        } else {
            row_ax0 = (int32_t)((int64_t)pose.Bq * y + pose.Cq);
            row_ay0 = (int32_t)((int64_t)pose.Eq * y + pose.Fq);
            if (pose.fast_pose) {
                rf_full_build_unsafe_pairs(&pose, row_ax0, row_ay0, unsafe);
            }
        }
        if (!ns) {
            if (pose.identity) {
                rf_full_plain_identity(&pose, hot, row, y, 0, APP_RENDER_W);
            } else if (pose.fast_pose) {
                if (glint_hot) {
                    rf_full_plain_rot_fast_hot(&pose, hot, row, y, 0,
                                               APP_RENDER_W, row_ax0,
                                               row_ay0);
                } else {
                    rf_full_plain_rot_fast(&pose, hot, row, y, 0,
                                           APP_RENDER_W, row_ax0,
                                           row_ay0);
                }
            } else {
                rf_full_plain_rot_generic(&pose, hot, row, y, 0, APP_RENDER_W,
                                          row_ax0, row_ay0);
            }
        } else {
            int bounds[2 + 2 * 16];
            int nb = 0;
            bounds[nb++] = 0;
            bounds[nb++] = APP_RENDER_W;
            for (int i = 0; i < ns; ++i) {
                bounds[nb++] = sspans[i].x0;
                bounds[nb++] = sspans[i].x1;
            }
            for (int i = 1; i < nb; ++i) {
                const int key = bounds[i];
                int j = i - 1;
                while (j >= 0 && bounds[j] > key) {
                    bounds[j + 1] = bounds[j];
                    --j;
                }
                bounds[j + 1] = key;
            }
            int a = bounds[0];
            for (int bi = 1; bi < nb; ++bi) {
                const int b = bounds[bi];
                if (b <= a) continue;
                const rf_fast_layer_t *al0 = NULL, *al1 = NULL;
                const uint8_t *st0 = NULL, *st1 = NULL;
                for (int j = 0; j < ns; ++j) {
                    if (sspans[j].x0 <= a && a < sspans[j].x1) {
                        const uint8_t *sp_st =
                            sspans[j].st + (uint32_t)(a - sspans[j].x0);
                        if (sspans[j].layer == &layers[0]) {
                            al0 = sspans[j].layer;
                            st0 = sp_st;
                        } else if (np_sheen_eff > 1 &&
                                   sspans[j].layer == &layers[1]) {
                            al1 = sspans[j].layer;
                            st1 = sp_st;
                        }
                    }
                }
                const int32_t ax0 = row_ax0 + pose.Aq * a;
                const int32_t ay0 = row_ay0 + pose.Dq * a;
                if (!al0 && !al1) {
                    if (pose.identity) {
                        rf_full_plain_identity(&pose, hot, row, y, a, b);
                    } else if (pose.fast_pose) {
                        if (glint_hot) {
                            rf_full_plain_rot_fast_hot(&pose, hot, row, y,
                                                       a, b, ax0, ay0);
                        } else {
                            rf_full_plain_rot_fast(&pose, hot, row, y, a,
                                                   b, ax0, ay0);
                        }
                    } else {
                        rf_full_plain_rot_generic(&pose, hot, row, y, a, b,
                                                  ax0, ay0);
                    }
                } else {
                    const uint64_t tp = rf_now_us();
                    if (pose.identity) {
                        rf_full_sheen_identity(&pose, hot, row, y, a, b,
                                               al0, st0, al1, st1);
                    } else if (pose.fast_pose) {
                        if (glint_hot) {
                            if (al0 && !al1) {
                                rf_full_sheen_rot_fast_hot1(&pose, hot, row,
                                                            y, a, b, ax0,
                                                            ay0, al0, st0);
                            } else if (!al0 && al1) {
                                rf_full_sheen_rot_fast_hot1(&pose, hot, row,
                                                            y, a, b, ax0,
                                                            ay0, al1, st1);
                            } else {
                                rf_full_sheen_rot_fast_hot(&pose, hot, row, y,
                                                           a, b, ax0, ay0,
                                                           al0, st0, al1,
                                                           st1);
                            }
                        } else {
                            rf_full_sheen_rot_fast(&pose, hot, row, y, a,
                                                   b, ax0, ay0, al0, st0,
                                                   al1, st1);
                        }
                    } else {
                        rf_full_sheen_rot_generic(&pose, hot, row, y, a, b,
                                                  ax0, ay0, al0, st0, al1, st1);
                    }
                    sheen_sum += rf_since_us(tp);
                }
                a = b;
            }
        }
        if (pose.fast_pose &&
            (unsafe[0] | unsafe[1] | unsafe[2] | unsafe[3] |
             unsafe[4] | unsafe[5] | unsafe[6] | unsafe[7]) != 0u) {
            rf_full_correct_unsafe_row(&pose, hot, row, y, unsafe, sspans, ns);
        }
        if (np) {
            const uint64_t tp = rf_now_us();
            rf_full_patch_petals(&pose, hot, row, y, pspans, np, sspans, ns,
                                 row_ax0, row_ay0);
            patch_sum += rf_since_us(tp);
        }
    }
    if (out) {
        out->wall_us = rf_since_us(t_start);
        out->sheen_us = sheen_sum > UINT32_MAX ? UINT32_MAX : (uint32_t)sheen_sum;
        out->patch_us = patch_sum > UINT32_MAX ? UINT32_MAX : (uint32_t)patch_sum;
    }
}

/* Common row split/self-check constants. Main handles [0, split), helper
 * handles [split, 480); the first 8 helper rows are used for the deterministic
 * self-check. Round-6j default split 260 (main 260 / helper 220 rows) comes
 * from the R6h-1 device scan where s260/s262 gave the best live sway times
 * (38.9/40.1/38.2 ms at s260); device bench `swaycfg` overrides it at runtime.
 * Host uses this default macro directly. */
#define RF_SWAY_HELPER_SPLIT 260
#define RF_SWAY_SELFCHECK_ROWS 8
#define RF_SWAY_SELFCHECK_BYTES \
    ((size_t)RF_SWAY_SELFCHECK_ROWS * APP_RENDER_W * sizeof(uint16_t))

typedef struct {
    size_t first_diff_byte; /* offset inside the compared helper row band */
    int row;                /* absolute destination row */
    int x;                  /* destination column */
    uint16_t ref_px, sc_px;
} rf_sway_selfcheck_info_t;

/* Deterministic range/self-check path shared by the device helper check and
 * the Host single-thread sanity check. `scratch` is the destination base for
 * absolute row `y0` (dst_y0 == y0), so exactly rows*960 bytes are written. */
static bool rf_sway_selfcheck_compare(
    const rf_sway_full_pose_t *pose, const rf_sway_hot_t *hot,
    const rf_fast_layer_t *layers, int np_sheen_eff,
    const rf_petal_pending_t *pend, const rf_petal_table_t *const *ptabs,
    int np_petal, bool glint_hot, uint16_t *scratch, size_t scratch_bytes,
    const uint16_t *target, int y0, int rows,
    rf_sway_selfcheck_info_t *info)
{
    if (info) memset(info, 0, sizeof(*info));
    if (!scratch || !target || rows <= 0 || y0 < 0 || y0 + rows > APP_RENDER_H) {
        return false;
    }
    const size_t bytes = (size_t)rows * (size_t)APP_RENDER_W * sizeof(uint16_t);
    if (scratch_bytes < bytes) return false;
    rf_sway_rows_stats_t st;
    rf_sway_full_rows(pose, hot, scratch, y0, y0, y0 + rows, layers,
                      np_sheen_eff, pend, ptabs, np_petal, glint_hot, &st);
    const uint16_t *ref = target + (size_t)y0 * (size_t)APP_RENDER_W;
    if (memcmp(scratch, ref, bytes) == 0) return true;
    const uint8_t *sb = (const uint8_t *)scratch;
    const uint8_t *rb = (const uint8_t *)ref;
    size_t diff = 0;
    while (diff < bytes && sb[diff] == rb[diff]) ++diff;
    if (info) {
        const size_t row_bytes = (size_t)APP_RENDER_W * sizeof(uint16_t);
        info->first_diff_byte = diff;
        info->row = y0 + (int)(diff / row_bytes);
        info->x = (int)((diff % row_bytes) / sizeof(uint16_t));
        const size_t off = (size_t)(info->row - y0) * (size_t)APP_RENDER_W +
                           (size_t)info->x;
        info->ref_px = ref[off];
        info->sc_px = scratch[off];
    }
    return false;
}

#if !defined(ESP_PLATFORM)
/* Host sanity unit: exercise the same range-base write and comparison path
 * with guarded scratch once per process. Any write outside 7,680 B or any
 * mismatch aborts so Host verification cannot silently skip it. */
static void rf_sway_host_selfcheck_once(
    const rf_sway_full_pose_t *pose, const rf_sway_hot_t *hot,
    const rf_fast_layer_t *layers, int np_sheen_eff,
    const rf_petal_pending_t *pend, const rf_petal_table_t *const *ptabs,
    int np_petal, bool glint_hot, const uint16_t *target)
{
    static bool done;
    if (done) return;
    done = true;
    const size_t bytes = RF_SWAY_SELFCHECK_BYTES;
    const size_t guard = 64u;
    uint8_t *mem = (uint8_t *)malloc(bytes + 2u * guard);
    if (!mem) {
        fprintf(stderr, "flower_fast host_selfcheck=FAIL reason=alloc\n");
        abort();
    }
    memset(mem, 0x5a, bytes + 2u * guard);
    uint16_t *scratch = (uint16_t *)(void *)(mem + guard);
    rf_sway_selfcheck_info_t info;
    const bool ok = rf_sway_selfcheck_compare(
        pose, hot, layers, np_sheen_eff, pend, ptabs, np_petal, glint_hot,
        scratch, bytes, target, RF_SWAY_HELPER_SPLIT, RF_SWAY_SELFCHECK_ROWS,
        &info);
    bool guard_ok = true;
    for (size_t i = 0; i < guard; ++i) {
        if (mem[i] != 0x5a || mem[guard + bytes + i] != 0x5a) {
            guard_ok = false;
            break;
        }
    }
    if (!ok || !guard_ok) {
        fprintf(stderr,
                "flower_fast host_selfcheck=FAIL split=%d rows=%d "
                "scratch_bytes=%zu guard_ok=%d first_diff_byte=%zu row=%d "
                "x=%d ref=%04x sc=%04x\n",
                RF_SWAY_HELPER_SPLIT, RF_SWAY_SELFCHECK_ROWS, bytes,
                guard_ok ? 1 : 0, info.first_diff_byte, info.row, info.x,
                (unsigned)info.ref_px, (unsigned)info.sc_px);
        free(mem);
        abort();
    }
    if (getenv("FLOWER_FAST_SELFCHECK_HOST")) {
        fprintf(stderr,
                "flower_fast host_selfcheck=OK split=%d rows=%d "
                "scratch_bytes=%zu guard_ok=1\n",
                RF_SWAY_HELPER_SPLIT, RF_SWAY_SELFCHECK_ROWS, bytes);
    }
    free(mem);
}
#endif

#if defined(ESP_PLATFORM)
/* Round-6c dual-core row split. The game render task runs on core 1; a
 * resident helper task on core 0 applies the second half of the fused sway
 * rows in parallel. Each range writes disjoint row bands, so no locks are
 * needed inside the kernels. The helper notifies the render task with a
 * FreeRTOS task notification; a sequence number rejects stale notifications.
 * If the helper ever times out, fails an msync, or disagrees with the main
 * thread's deterministic recomputation of its first rows, it is permanently
 * disabled and the main thread recomputes the range single-core. */
#define RF_SWAY_HELPER_STACK_BYTES (12u * 1024u)
/* Priority 3 stays below the core-0 presenter strip worker (priority 4) and
 * touch/IMU work (priority 5), so the presenter can submit DMA strips while
 * the helper renders. */
#define RF_SWAY_HELPER_PRIORITY 3u
#define RF_SWAY_HELPER_CORE 0
#define RF_SWAY_HELPER_WAIT_MS 500u
#define RF_SWAY_HELPER_MAX_TARGETS 3
#define RF_SWAY_HELPER_MSYNC_LIMIT_US 300u

typedef struct {
    uint16_t *target;
    int y0, y1;
    rf_sway_full_pose_t pose;
    rf_sway_hot_t hot;
    const uint16_t *soft_ptrs[256];
    const uint16_t *vig_ptrs[256];
    rf_fast_layer_t layers[2];
    rf_petal_pending_t pend[RF_SWAY_MAX_PETAL_PENDING];
    const rf_petal_table_t *ptabs[RF_SWAY_MAX_PETAL_PENDING];
    int np_sheen_eff, np_petal;
    bool glint_hot;
    TaskHandle_t main_handle;
    uint32_t seq;
    uint32_t done_seq;
    int err;
    uint32_t helper_us;
    uint32_t msync_us;
    bool msync;
    rf_sway_rows_stats_t rows;
} rf_sway_job_t;

static rf_sway_job_t s_sway_job;
static TaskHandle_t s_sway_helper_task;
static StaticTask_t s_sway_helper_tcb;
static StackType_t s_sway_helper_stack[RF_SWAY_HELPER_STACK_BYTES]
    __attribute__((aligned(16)));
static bool s_sway_helper_create_tried;
static bool s_sway_helper_static_logged;
static int s_sway_helper_split = RF_SWAY_HELPER_SPLIT;
static UBaseType_t s_sway_helper_priority = (UBaseType_t)RF_SWAY_HELPER_PRIORITY;
/* Start with the helper cache writeback enabled to measure its cost once,
 * then keep it only if it is below RF_SWAY_HELPER_MSYNC_LIMIT_US; the
 * presenter's DMA2D sync covers the framebuffer in all cases. */
static bool s_sway_helper_msync = true;
static bool s_sway_helper_msync_measured;
static volatile bool s_sway_helper_disabled;
static uint32_t s_sway_seq;
static uint16_t *s_sway_selfcheck_scratch;
static const uint16_t *s_sway_checked_targets[RF_SWAY_HELPER_MAX_TARGETS];
static int s_sway_checked_count;

static void rf_sway_helper_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) == 0u) continue;
        const uint32_t seq =
            __atomic_load_n(&s_sway_job.seq, __ATOMIC_ACQUIRE);
        if (seq == 0u ||
            seq == __atomic_load_n(&s_sway_job.done_seq, __ATOMIC_RELAXED)) {
            continue;
        }
        rf_sway_rows_stats_t rows;
        static bool s_sway_helper_sp_logged;
        if (!s_sway_helper_sp_logged) {
            s_sway_helper_sp_logged = true;
            const bool in_rtc = esp_ptr_in_rtc_dram_fast(&rows) ||
                                esp_ptr_in_rtc_iram_fast(&rows);
            ESP_LOGI("flower", "flower_fast sway_helper sp=%p in_rtc=%d",
                     (void *)&rows, in_rtc ? 1 : 0);
        }
        const uint64_t t0 = rf_now_us();
        uint16_t *const band = s_sway_job.target +
            (size_t)s_sway_job.y0 * (size_t)APP_RENDER_W;
        rf_sway_full_rows(&s_sway_job.pose, &s_sway_job.hot, band,
                          s_sway_job.y0, s_sway_job.y0, s_sway_job.y1,
                          s_sway_job.layers, s_sway_job.np_sheen_eff,
                          s_sway_job.pend, s_sway_job.ptabs,
                          s_sway_job.np_petal, s_sway_job.glint_hot, &rows);
        const uint16_t *base = band;
        const size_t bytes = (size_t)(s_sway_job.y1 - s_sway_job.y0) *
                             (size_t)APP_RENDER_W * sizeof(uint16_t);
        uint32_t msync_us = 0;
        esp_err_t err = ESP_OK;
        if (s_sway_job.msync) {
            /* The Engine framebuffer is only 4-byte aligned on device, so
             * the row range start is not cache-line aligned even though
             * 960 B/row is a multiple of 64 B. Measure writeback separately
             * so the adaptive path can drop it when it exceeds the limit. */
            const uint64_t ts = rf_now_us();
            err = esp_cache_msync((void *)base, bytes,
                                  ESP_CACHE_MSYNC_FLAG_DIR_C2M |
                                      ESP_CACHE_MSYNC_FLAG_UNALIGNED);
            msync_us = rf_since_us(ts);
        }
        s_sway_job.rows = rows;
        s_sway_job.msync_us = msync_us;
        s_sway_job.helper_us = rf_since_us(t0);
        s_sway_job.err = (int)err;
        __atomic_store_n(&s_sway_job.done_seq, seq, __ATOMIC_RELEASE);
        TaskHandle_t main_handle = s_sway_job.main_handle;
        if (main_handle) (void)xTaskNotifyGive(main_handle);
        static bool s_sway_helper_hwm_logged;
        if (!s_sway_helper_hwm_logged) {
            s_sway_helper_hwm_logged = true;
            ESP_LOGI("flower", "flower_fast sway_helper high_water=%lu",
                     (unsigned long)uxTaskGetStackHighWaterMark(NULL));
        }
    }
}

/* Runtime bench hook: update the helper priority (task exists or will be
 * created), the main/helper row split, and the glint table cap. Changing the
 * split or cap clears the checked-target list so the next helper band runs
 * the deterministic self-check again with the current hot struct (gcap
 * bypasses the already-built table for ids above the cap, using the exact
 * dense rare arithmetic; the table itself is not rebuilt). */
void render_fast_sway_helper_config(int prio, int split, int gcap)
{
    int p = prio;
    if (p < 0) p = 0;
    if (p >= (int)configMAX_PRIORITIES) p = (int)configMAX_PRIORITIES - 1;
    if (split < 1) split = 1;
    if (split > APP_RENDER_H - RF_SWAY_SELFCHECK_ROWS) {
        split = APP_RENDER_H - RF_SWAY_SELFCHECK_ROWS;
    }
    int g = gcap;
    if (g < (int)RF_GLINT_GCAP_MIN) g = (int)RF_GLINT_GCAP_MIN;
    if (g > (int)RF_GLINT_TABLE_STATES) g = (int)RF_GLINT_TABLE_STATES;
    bool reset_check = false;
    s_sway_helper_priority = (UBaseType_t)p;
    if (s_sway_helper_task) {
        vTaskPrioritySet(s_sway_helper_task, (UBaseType_t)p);
    }
    if (s_sway_helper_split != split) {
        s_sway_helper_split = split;
        reset_check = true;
    }
    if (s_glint_gcap != (uint32_t)g) {
        s_glint_gcap = (uint32_t)g;
        reset_check = true;
    }
    if (reset_check) s_sway_checked_count = 0;
    ESP_LOGI("flower", "flower_fast swaycfg prio=%d split=%d gcap=%d task=%d",
             p, split, g, s_sway_helper_task != NULL ? 1 : 0);
}

static bool rf_sway_helper_ensure_task(void)
{
    if (s_sway_helper_task) return !s_sway_helper_disabled;
    if (s_sway_helper_disabled || s_sway_helper_create_tried) return false;
    s_sway_helper_create_tried = true;
    s_sway_helper_task = xTaskCreateStaticPinnedToCore(
        rf_sway_helper_task, "sway_helper",
        (configSTACK_DEPTH_TYPE)RF_SWAY_HELPER_STACK_BYTES, NULL,
        s_sway_helper_priority, s_sway_helper_stack, &s_sway_helper_tcb,
        RF_SWAY_HELPER_CORE);
    if (s_sway_helper_task == NULL) {
        s_sway_helper_disabled = true;
        ESP_LOGE("flower",
                 "flower_fast sway_helper=0 reason=create_failed rc=%d",
                 (int)pdFAIL);
        return false;
    }
    if (!s_sway_helper_static_logged) {
        s_sway_helper_static_logged = true;
        ESP_LOGI("flower",
                 "flower_fast sway_helper static_stack=%p tcb=%p rtc_free=%lu int_free=%lu",
                 (void *)s_sway_helper_stack, (void *)&s_sway_helper_tcb,
                 (unsigned long)heap_caps_get_free_size(MALLOC_CAP_RTCRAM),
                 (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
    return true;
}

static void rf_sway_helper_disable(const char *reason, int detail)
{
    if (!s_sway_helper_disabled) {
        s_sway_helper_disabled = true;
        ESP_LOGE("flower", "flower_fast sway_helper=0 reason=%s detail=%d",
                 reason, detail);
    }
}

static void rf_sway_helper_load_job(
    const rf_sway_full_pose_t *pose, const rf_sway_hot_t *hot,
    const uint16_t *const *soft_ptrs, const uint16_t *const *vig_ptrs,
    const rf_fast_layer_t *layers,
    int np_sheen_eff, const rf_petal_pending_t *pend,
    const rf_petal_table_t *const *ptabs, int np_petal, bool glint_hot,
    uint16_t *target, int y0, int y1, bool use_msync)
{
    rf_sway_job_t *j = &s_sway_job;
    j->target = target;
    j->y0 = y0;
    j->y1 = y1;
    memcpy(j->soft_ptrs, soft_ptrs, sizeof(j->soft_ptrs));
    memcpy(j->vig_ptrs, vig_ptrs, sizeof(j->vig_ptrs));
    memset(j->layers, 0, sizeof(j->layers));
    memcpy(j->layers, layers, sizeof(j->layers));
    memset(j->pend, 0, sizeof(j->pend));
    memcpy(j->pend, pend, sizeof(j->pend));
    memset(j->ptabs, 0, sizeof(j->ptabs));
    memcpy(j->ptabs, ptabs, sizeof(j->ptabs));
    j->pose = *pose;
    j->pose.soft_ptrs = j->soft_ptrs;
    j->hot = *hot;
    j->hot.vig_ptrs = j->vig_ptrs;
    j->np_sheen_eff = np_sheen_eff;
    j->np_petal = np_petal;
    j->glint_hot = glint_hot;
    j->msync = use_msync;
}

static uint32_t rf_sway_helper_submit(void)
{
    rf_sway_job_t *j = &s_sway_job;
    j->main_handle = xTaskGetCurrentTaskHandle();
    (void)ulTaskNotifyTake(pdTRUE, 0);
    __atomic_store_n(&j->done_seq, 0u, __ATOMIC_RELAXED);
    const uint32_t seq = ++s_sway_seq;
    j->seq = seq;
    __atomic_store_n(&j->seq, seq, __ATOMIC_RELEASE);
    (void)xTaskNotifyGive(s_sway_helper_task);
    return seq;
}

static bool rf_sway_helper_wait(uint32_t seq, uint32_t *wait_us_out)
{
    const uint64_t t0 = rf_now_us();
    const TickType_t start = xTaskGetTickCount();
    const TickType_t max_ticks = pdMS_TO_TICKS(RF_SWAY_HELPER_WAIT_MS);
    bool done = false;
    for (;;) {
        const TickType_t now = xTaskGetTickCount();
        const TickType_t elapsed = now - start;
        if (elapsed >= max_ticks) break;
        const TickType_t rem = max_ticks - elapsed;
        if (ulTaskNotifyTake(pdTRUE, rem) == 0u) break;
        if (__atomic_load_n(&s_sway_job.done_seq, __ATOMIC_ACQUIRE) == seq) {
            done = true;
            break;
        }
    }
    if (!done &&
        __atomic_load_n(&s_sway_job.done_seq, __ATOMIC_ACQUIRE) == seq) {
        done = true;
    }
    if (wait_us_out) *wait_us_out = rf_since_us(t0);
    return done;
}

static bool rf_sway_helper_target_known(const uint16_t *target)
{
    for (int i = 0; i < s_sway_checked_count; ++i) {
        if (s_sway_checked_targets[i] == target) return true;
    }
    return false;
}

static void rf_sway_helper_mark_target(const uint16_t *target)
{
    if (s_sway_checked_count < RF_SWAY_HELPER_MAX_TARGETS) {
        s_sway_checked_targets[s_sway_checked_count++] = target;
    }
}

static bool rf_sway_helper_selfcheck(uint16_t *target)
{
    if (rf_sway_helper_target_known(target)) return true;
    if (!s_sway_selfcheck_scratch) {
        s_sway_selfcheck_scratch =
            (uint16_t *)rf_psram_alloc(RF_SWAY_SELFCHECK_BYTES);
        if (!s_sway_selfcheck_scratch ||
            ((uintptr_t)s_sway_selfcheck_scratch & 3u) != 0u) {
            if (s_sway_selfcheck_scratch) rf_psram_free(s_sway_selfcheck_scratch);
            s_sway_selfcheck_scratch = NULL;
            ESP_LOGE("flower",
                     "flower_fast sway_helper_selfcheck=FAIL reason=scratch_alloc");
            return false;
        }
    }
    const rf_sway_job_t *j = &s_sway_job;
    rf_sway_selfcheck_info_t info;
    const bool ok = rf_sway_selfcheck_compare(
        &j->pose, &j->hot, j->layers, j->np_sheen_eff, j->pend, j->ptabs,
        j->np_petal, j->glint_hot, s_sway_selfcheck_scratch,
        RF_SWAY_SELFCHECK_BYTES, target, j->y0, RF_SWAY_SELFCHECK_ROWS,
        &info);
    if (!ok) {
        ESP_LOGE("flower",
                 "flower_fast sway_helper_selfcheck=FAIL split=%d rows=%d "
                 "target=%p first_diff_byte=%zu row=%d x=%d ref=%04x sc=%04x",
                 j->y0, RF_SWAY_SELFCHECK_ROWS, (void *)target,
                 info.first_diff_byte, info.row, info.x,
                 (unsigned)info.ref_px, (unsigned)info.sc_px);
        return false;
    }
    ESP_LOGI("flower",
             "flower_fast sway_helper_selfcheck=OK split=%d rows=%d target=%p",
             j->y0, RF_SWAY_SELFCHECK_ROWS, (void *)target);
    rf_sway_helper_mark_target(target);
    return true;
}

static bool rf_sway_helper_status(void)
{
    return !s_sway_helper_disabled;
}

static void rf_sway_helper_shutdown(void)
{
    if (s_sway_selfcheck_scratch) {
        rf_psram_free(s_sway_selfcheck_scratch);
        s_sway_selfcheck_scratch = NULL;
    }
    s_sway_checked_count = 0;
}
#endif /* ESP_PLATFORM */

static bool rf_sway_full_finish_impl(render_ctx_t *ctx, float cx, float cy,
                                     float size, float rot, uint8_t soft_a8,
                                     uint8_t glint_ta, uint8_t vig_ta, int level)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return false;
    const bool petal_failed = fast->sway_petal_failed;
    const bool sheen_failed = fast->sway_capture_failed;
    const bool sheen_capture = fast->sway_sheen_capture;
    const int np_petal = fast->sway_petal_pending_count;
    const int np_sheen = fast->rest_sheen_pending_count;
    fast->sway_petal_capture = false;
    fast->sway_sheen_capture = false;
    bool ok = false;
    uint16_t *const target = fast->target;
    rf_fast_layer_t layers[2];
    memset(layers, 0, sizeof(layers));
    rf_fast_vig_t vig;
    memset(&vig, 0, sizeof(vig));
    rf_sway_hot_t hot;
    memset(&hot, 0, sizeof(hot));
    rf_sway_full_pose_t pose;
    memset(&pose, 0, sizeof(pose));
    rf_petal_pending_t pend[RF_SWAY_MAX_PETAL_PENDING];
    memset(pend, 0, sizeof(pend));
    const rf_petal_table_t *ptabs[RF_SWAY_MAX_PETAL_PENDING];
    memset(ptabs, 0, sizeof(ptabs));
    const uint16_t *soft_ptrs[256];
    const uint16_t *vig_ptrs[256];
    const bool use_glint = level >= 1 && glint_ta != 0u;
    const bool use_vig = level >= 2;
    const bool use_sheen = level >= 3;
    const int np_sheen_eff = use_sheen ? np_sheen : 0;
    memset(soft_ptrs, 0, sizeof(soft_ptrs));
    memset(vig_ptrs, 0, sizeof(vig_ptrs));
    if (petal_failed || sheen_failed || !sheen_capture ||
        np_petal < 0 || np_petal > RF_SWAY_MAX_PETAL_PENDING ||
        np_sheen < 0 || np_sheen > 2 || !render_fast_sway_overlay_available(ctx) ||
        vig_ta != 242U || !fast->target) {
        goto done;
    }
    rf_state_map_t *gm = &fast->glint_map;
    if (((uintptr_t)gm->map & 3u) != 0u) goto done;
    if (use_glint) {
        if (gm->table_states != gm->state_count ||
            gm->state_count > RF_GLINT_TABLE_STATES ||
            (gm->rare_total && !gm->rare_direct) ||
            !rf_state_prepare(gm, glint_ta)) {
            goto done;
        }
    }
    if (use_vig) {
        if (!rf_fast_vig_prepare(fast, &vig)) goto done;
        if (!fast->vig_map.table16 || fast->vig_map.state_count > 255u) goto done;
        for (uint32_t id = 1; id <= fast->vig_map.state_count; ++id) {
            if (!fast->vig_map.state_flags || fast->vig_map.state_flags[id]) {
                vig_ptrs[id] = fast->vig_map.table16 +
                    (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES;
            }
        }
    }
    if (np_sheen_eff > 0) {
        if (!rf_fast_layer_prepare(fast, np_sheen_eff, layers)) goto done;
        uint32_t ms = 0;
        for (int i = 0; i < np_sheen_eff; ++i) {
            if (layers[i].t->max_row_spans > 8u) goto done;
            ms += layers[i].t->max_row_spans;
        }
        if (ms > 16u) goto done;
    }
    uint32_t pmax = 0;
    memcpy(pend, fast->sway_petal_pending, sizeof(pend));
    for (int i = 0; i < np_petal; ++i) {
        if (pend[i].table < 0 || pend[i].table >= RF_PETAL_TABLE_COUNT) goto done;
        const rf_petal_table_t *t = &fast->petal_tables[pend[i].table];
        if (!t->valid || !t->spans || !t->rgb || !t->alpha || !t->span_count) {
            goto done;
        }
        ptabs[i] = t;
        pmax += t->max_row_spans;
    }
    if (pmax > 64u) goto done;
    {
        int k = (int)lroundf(size);
        if (k < 2) k = 2;
        const int frame_idx = k <= 516 ? APP_RENDER_HERO_480 : APP_RENDER_HERO_552;
        const Rectangle src = ctx->hero_src[frame_idx];
        const rf_frame_t *fr =
            rf_lookup(fast, ctx->hero.atlas.texture.id, (int)src.x, (int)src.y);
        if (!fr || (int)src.width != (int)fr->w || (int)src.height != (int)fr->h ||
            !fr->opaque) {
            goto done;
        }
        const rf_atlas_t *atlas = &fast->atlases[fr->atlas];
        if (!atlas->valid) goto done;
        rf_state_map_t *soft = &fast->soft_map;
        if (!rf_state_prepare(soft, soft_a8)) goto done;
        if (soft->w != APP_RENDER_W / 2 || soft->h != APP_RENDER_H / 2 ||
            soft->wide || soft->table_states < soft->state_count ||
            !soft->map || !soft->table16 || !soft->state_count ||
            soft->state_count > 255u ||
            ((uintptr_t)target & 3u) != 0u || fast->tw != APP_RENDER_W ||
            fast->th != APP_RENDER_H || fast->stride != (size_t)APP_RENDER_W) {
            goto done;
        }
        for (uint32_t id = 1; id <= soft->state_count; ++id) {
            if (!soft->state_flags || soft->state_flags[id]) {
                soft_ptrs[id] = soft->table16 +
                    (size_t)(id - 1u) * RF_STATE_TABLE16_ENTRIES;
            }
        }
        pose.atlas = atlas;
        pose.fr = fr;
        pose.sw = (int)src.width;
        pose.sh = (int)src.height;
        pose.srcbase = atlas->rgb;
        pose.atlas_w = atlas->width;
        pose.fx0 = (int)fr->x;
        pose.fy0 = (int)fr->y;
        pose.src_base0 = atlas->rgb +
            (size_t)pose.fy0 * (size_t)pose.atlas_w + (size_t)pose.fx0;
        pose.soft_map = (const uint8_t *)soft->map;
        pose.soft_ptrs = soft_ptrs;
        pose.soft_w = soft->w;
        pose.bg_px = fast->sway_bg_px;
        if (fabsf(rot) < 0.05f) {
            const int left = rf_py_round((double)cx - (double)k * 0.5);
            const int top = rf_py_round((double)cy - (double)k * 0.5);
            if (left > 0 || top > 0 || left + k < APP_RENDER_W ||
                top + k < APP_RENDER_H) {
                goto done;
            }
            rf_sample_step_t xstep = rf_sample_step(-left, pose.sw, k);
            for (int x = 0; x < APP_RENDER_W; ++x) {
                const int sx = rf_sample_next(&xstep);
                if (sx < 0 || sx >= pose.sw) goto done;
                pose.xmap[x] = (int16_t)sx;
            }
            pose.ystep = rf_sample_step(-top, pose.sh, k);
            rf_sample_step_t ycheck = pose.ystep;
            for (int y = 0; y < APP_RENDER_H; ++y) {
                const int sy = rf_sample_next(&ycheck);
                if (sy < 0 || sy >= pose.sh ||
                    (unsigned)(pose.fy0 + sy) >= (unsigned)atlas->height) {
                    goto done;
                }
            }
            pose.identity = true;
        } else {
            int nw = 0, nh = 0;
            rf_pil_rot_bounds(k, k, (double)rot, &nw, &nh);
            const double dx0 = (double)rf_py_round((double)cx - (double)nw * 0.5);
            const double dy0 = (double)rf_py_round((double)cy - (double)nh * 0.5);
            const float dest_x = (float)(dx0 + (double)nw * 0.5);
            const float dest_y = (float)(dy0 + (double)nh * 0.5);
            const float ox = (float)k * 0.5f, oy = (float)k * 0.5f;
            const float rotation = -rot;
            const float rad =
                (fabsf(rotation) >= 360.0f ? fmodf(rotation, 360.0f) : rotation) *
                0.01745329252f;
            const float cs = cosf(rad), sn = sinf(rad), kf = (float)k;
            const float swf = (float)pose.sw, shf = (float)pose.sh;
            const double ratio_x = (double)pose.sw / (double)kf;
            const double ratio_y = (double)pose.sh / (double)kf;
            const double csf = (double)cs, snf = (double)sn;
            const double dxc = 0.5 - (double)dest_x;
            const double dyc = 0.5 - (double)dest_y;
            const double oxd = (double)ox, oyd = (double)oy;
            const double scale_d = (double)(1 << 20);
            const int32_t Aq = (int32_t)llround(csf * ratio_x * scale_d);
            const int32_t Bq = (int32_t)llround(snf * ratio_x * scale_d);
            const int32_t Cq =
                (int32_t)llround((dxc * csf + dyc * snf + oxd) * ratio_x * scale_d);
            const int32_t Dq = (int32_t)llround(-snf * ratio_y * scale_d);
            const int32_t Eq = (int32_t)llround(csf * ratio_y * scale_d);
            const int32_t Fq = (int32_t)llround((-dxc * snf + dyc * csf + oyd) *
                                                ratio_y * scale_d);
            const int32_t margin = 4096;
            const int32_t maxx = (int32_t)((double)pose.sw * scale_d) - margin;
            const int32_t maxy = (int32_t)((double)pose.sh * scale_d) - margin;
            static const int cxs[4] = {0, APP_RENDER_W - 1, 0, APP_RENDER_W - 1};
            static const int cys[4] = {0, 0, APP_RENDER_H - 1, APP_RENDER_H - 1};
            bool fast_pose = true;
            for (int ci = 0; ci < 4; ++ci) {
                const int64_t axv = (int64_t)Aq * cxs[ci] + (int64_t)Bq * cys[ci] + Cq;
                const int64_t ayv = (int64_t)Dq * cxs[ci] + (int64_t)Eq * cys[ci] + Fq;
                if (axv < margin || axv > maxx || ayv < margin || ayv > maxy) {
                    fast_pose = false;
                    break;
                }
            }
            pose.identity = false;
            pose.fast_pose = fast_pose;
            pose.Aq = Aq; pose.Bq = Bq; pose.Cq = Cq;
            pose.Dq = Dq; pose.Eq = Eq; pose.Fq = Fq;
            pose.margin = margin; pose.maxx = maxx; pose.maxy = maxy;
            pose.dest_x = dest_x; pose.dest_y = dest_y;
            pose.ox = ox; pose.oy = oy; pose.kf = kf;
            pose.cs = cs; pose.sn = sn; pose.swf = swf; pose.shf = shf;
        }
    }
    hot.vig_ptrs = vig_ptrs;
    hot.gmap = (const uint16_t *)gm->map;
    hot.grare_packed = gm->rare_packed_all;
    hot.gtable0 = gm->table_id0 ? gm->table_id0 : gm->table;
    /* Hot kernels always read a 240x240 map to index vig_ptrs; without a vig
     * layer every entry in vig_ptrs is NULL, so reuse the validated soft map
     * as a safe zero-result dummy source instead of dereferencing NULL. */
    hot.vmap = use_vig ? vig.map : (const uint8_t *)fast->soft_map.map;
    hot.gtable_states = rf_state_table_cap(gm);
    hot.gta = glint_ta;
    hot.glint_on = use_glint;
    hot.vig_on = use_vig;
    const bool glint_hot = use_glint &&
                           gm->table_id0 != NULL &&
                           gm->table_states == RF_GLINT_TABLE_STATES &&
                           gm->rare_direct &&
                           gm->rare_packed_all != NULL &&
                           hot.gtable_states == RF_GLINT_TABLE_STATES;
    {
        rf_sway_rows_stats_t main_rows;
        memset(&main_rows, 0, sizeof(main_rows));
        rf_sway_rows_stats_t helper_rows;
        memset(&helper_rows, 0, sizeof(helper_rows));
        rf_sway_rows_stats_t recompute_rows;
        memset(&recompute_rows, 0, sizeof(recompute_rows));
        uint32_t helper_us = 0, wait_us = 0;
        uint64_t total_wall_us = 0;
        bool helper_submitted = false;
        bool helper_ok = false;
#if defined(ESP_PLATFORM)
        const int split = s_sway_helper_split;
        const size_t cache_line = esp_cache_get_line_size_by_addr(target);
        const bool helper_eligible = !s_sway_helper_disabled && cache_line != 0u;
        if (helper_eligible && rf_sway_helper_ensure_task()) {
            const bool job_msync = s_sway_helper_msync;
            rf_sway_helper_load_job(&pose, &hot, soft_ptrs, vig_ptrs,
                                    layers, np_sheen_eff, pend, ptabs, np_petal,
                                    glint_hot, target, split,
                                    APP_RENDER_H, job_msync);
            const uint64_t wall_start = rf_now_us();
            const uint32_t seq = rf_sway_helper_submit();
            rf_sway_full_rows(&pose, &hot, target, 0, 0,
                              split, layers, np_sheen_eff, pend,
                              ptabs, np_petal, glint_hot, &main_rows);
            uint32_t wait_chunk = 0;
            const bool helper_done = rf_sway_helper_wait(seq, &wait_chunk);
            wait_us += wait_chunk;
            uint64_t wall_mid = rf_now_us();
            helper_submitted = true;
            if (helper_done) {
                const int err =
                    __atomic_load_n(&s_sway_job.err, __ATOMIC_RELAXED);
                const uint32_t job_us =
                    __atomic_load_n(&s_sway_job.helper_us, __ATOMIC_RELAXED);
                uint32_t job_msync_us =
                    __atomic_load_n(&s_sway_job.msync_us, __ATOMIC_RELAXED);
                helper_us += job_us;
                fast->stats.sway_msync_us += job_msync_us;
                if (!s_sway_helper_msync_measured) {
                    s_sway_helper_msync_measured = true;
                    ESP_LOGI("flower",
                             "flower_fast sway_msync_measure=%lu us limit=%lu",
                             (unsigned long)job_msync_us,
                             (unsigned long)RF_SWAY_HELPER_MSYNC_LIMIT_US);
                    if (s_sway_helper_msync &&
                        job_msync_us > RF_SWAY_HELPER_MSYNC_LIMIT_US) {
                        s_sway_helper_msync = false;
                        s_sway_checked_count = 0;
                        ESP_LOGI("flower",
                                 "flower_fast sway_msync=0 reason=over_limit "
                                 "measurement_us=%lu",
                                 (unsigned long)job_msync_us);
                    }
                }
                if (err == (int)ESP_OK) {
                    helper_rows = s_sway_job.rows;
                    if (rf_sway_helper_selfcheck(target)) {
                        helper_ok = true;
                    } else if (!job_msync) {
                        /* No-msync writes were not visible to the core-1
                         * reader (or failed self-check): restore writeback,
                         * recompute this band with msync and verify again. */
                        s_sway_helper_msync = true;
                        rf_sway_helper_load_job(
                            &pose, &hot, soft_ptrs, vig_ptrs,
                            layers, np_sheen_eff, pend, ptabs, np_petal,
                            glint_hot, target, split,
                            APP_RENDER_H, true);
                        const uint32_t seq2 = rf_sway_helper_submit();
                        uint32_t wait2 = 0;
                        const bool done2 =
                            rf_sway_helper_wait(seq2, &wait2);
                        wait_us += wait2;
                        wall_mid = rf_now_us();
                        if (done2) {
                            const int err2 = __atomic_load_n(
                                &s_sway_job.err, __ATOMIC_RELAXED);
                            helper_us += __atomic_load_n(
                                &s_sway_job.helper_us, __ATOMIC_RELAXED);
                            job_msync_us = __atomic_load_n(
                                &s_sway_job.msync_us, __ATOMIC_RELAXED);
                            fast->stats.sway_msync_us += job_msync_us;
                            if (err2 == (int)ESP_OK) {
                                helper_rows = s_sway_job.rows;
                                if (rf_sway_helper_selfcheck(target)) {
                                    helper_ok = true;
                                } else {
                                    rf_sway_helper_disable(
                                        "selfcheck_failed_msync", 0);
                                }
                            } else {
                                rf_sway_helper_disable("msync_failed_retry",
                                                       err2);
                            }
                        } else {
                            rf_sway_helper_disable("wait_timeout_retry", 0);
                        }
                    } else {
                        rf_sway_helper_disable("selfcheck_failed", 0);
                    }
                } else {
                    rf_sway_helper_disable("msync_failed", err);
                }
            } else {
                rf_sway_helper_disable("wait_timeout", 0);
            }
            if (helper_ok) {
                total_wall_us = wall_mid >= wall_start ? wall_mid - wall_start : 0;
            } else {
                uint16_t *const band = target +
                    (size_t)split * (size_t)APP_RENDER_W;
                rf_sway_full_rows(&pose, &hot, band, split,
                                  split, APP_RENDER_H, layers,
                                  np_sheen_eff, pend, ptabs, np_petal, glint_hot,
                                  &recompute_rows);
                const uint64_t wall_end = rf_now_us();
                total_wall_us = wall_end >= wall_start ? wall_end - wall_start : 0;
            }
        }
#endif
        if (!helper_submitted) {
            rf_sway_full_rows(&pose, &hot, target, 0, 0, APP_RENDER_H, layers,
                              np_sheen_eff, pend, ptabs, np_petal, glint_hot,
                              &main_rows);
#if !defined(ESP_PLATFORM)
            rf_sway_host_selfcheck_once(&pose, &hot, layers, np_sheen_eff,
                                        pend, ptabs, np_petal, glint_hot, target);
#endif
            const uint32_t fuse = main_rows.wall_us > main_rows.patch_us
                ? main_rows.wall_us - main_rows.patch_us : 0u;
            const uint32_t plain = fuse > main_rows.sheen_us
                ? fuse - main_rows.sheen_us : 0u;
            fast->stats.sway_fuse_us += fuse;
            fast->stats.sway_plain_us += plain;
            fast->stats.sway_sheen_us += main_rows.sheen_us;
            fast->stats.confetti_us += main_rows.patch_us;
            fast->stats.sway_main_us += main_rows.wall_us;
        } else if (helper_ok) {
            const uint32_t main_fuse = main_rows.wall_us > main_rows.patch_us
                ? main_rows.wall_us - main_rows.patch_us : 0u;
            const uint32_t main_plain = main_fuse > main_rows.sheen_us
                ? main_fuse - main_rows.sheen_us : 0u;
            const uint32_t h_fuse = helper_rows.wall_us > helper_rows.patch_us
                ? helper_rows.wall_us - helper_rows.patch_us : 0u;
            const uint32_t h_plain = h_fuse > helper_rows.sheen_us
                ? h_fuse - helper_rows.sheen_us : 0u;
            const uint32_t total_wall = total_wall_us > UINT32_MAX
                ? UINT32_MAX : (uint32_t)total_wall_us;
            const uint32_t fuse = total_wall > main_rows.patch_us
                ? total_wall - main_rows.patch_us : 0u;
            fast->stats.sway_fuse_us += fuse;
            fast->stats.sway_plain_us += main_plain + h_plain;
            fast->stats.sway_sheen_us +=
                main_rows.sheen_us + helper_rows.sheen_us;
            fast->stats.confetti_us +=
                main_rows.patch_us + helper_rows.patch_us;
            fast->stats.sway_main_us += main_rows.wall_us;
            fast->stats.sway_helper_us += helper_us;
            fast->stats.sway_wait_us += wait_us;
        } else {
            const uint32_t main_fuse = main_rows.wall_us > main_rows.patch_us
                ? main_rows.wall_us - main_rows.patch_us : 0u;
            const uint32_t main_plain = main_fuse > main_rows.sheen_us
                ? main_fuse - main_rows.sheen_us : 0u;
            const uint32_t r_fuse = recompute_rows.wall_us > recompute_rows.patch_us
                ? recompute_rows.wall_us - recompute_rows.patch_us : 0u;
            const uint32_t r_plain = r_fuse > recompute_rows.sheen_us
                ? r_fuse - recompute_rows.sheen_us : 0u;
            const uint32_t total_wall = total_wall_us > UINT32_MAX
                ? UINT32_MAX : (uint32_t)total_wall_us;
            const uint32_t fuse = total_wall > main_rows.patch_us
                ? total_wall - main_rows.patch_us : 0u;
            fast->stats.sway_fuse_us += fuse;
            fast->stats.sway_plain_us += main_plain + r_plain;
            fast->stats.sway_sheen_us +=
                main_rows.sheen_us + recompute_rows.sheen_us;
            fast->stats.confetti_us +=
                main_rows.patch_us + recompute_rows.patch_us;
            fast->stats.sway_main_us +=
                main_rows.wall_us + recompute_rows.wall_us;
            fast->stats.sway_helper_us += helper_us;
            fast->stats.sway_wait_us += wait_us;
        }
        if (use_glint) {
            fast->stats.sway_glint_zero += gm->count_zero;
            fast->stats.sway_glint_tab += gm->count_tab;
            fast->stats.sway_glint_rare += gm->count_rare;
            fast->stats.sway_glint_noop += gm->count_noop;
        }
        fast->stats.draws += (use_glint ? 1u : 0u) + (uint32_t)np_sheen_eff +
                             (uint32_t)np_petal + 1u;
        fast->stats.blend_px += (uint32_t)RF_PLATE_PIXELS;
        fast->stats.fullscreen_ops += 1u;
        fast->stats.fullscreen_px += (uint32_t)RF_PLATE_PIXELS;
        ok = true;
    }

done:
    fast->sway_petal_capture = false;
    fast->sway_petal_failed = false;
    fast->sway_petal_pending_count = 0;
    fast->sway_sheen_capture = false;
    fast->sway_capture_failed = false;
    fast->rest_sheen_pending_count = 0;
    return ok;
}

bool render_fast_sway_full_finish(render_ctx_t *ctx, float cx, float cy,
                                  float size, float rot, uint8_t soft_a8,
                                  uint8_t glint_ta, uint8_t vig_ta)
{
    return rf_sway_full_finish_impl(ctx, cx, cy, size, rot, soft_a8, glint_ta,
                                    vig_ta, 3);
}

bool render_fast_sway_overlay_finish(render_ctx_t *ctx, uint8_t glint_ta,
                                     uint8_t vig_ta)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->sway_sheen_capture) return false;
    fast->sway_sheen_capture = false;
    const bool failed = fast->sway_capture_failed;
    fast->sway_capture_failed = false;
    const int np = fast->rest_sheen_pending_count;
    fast->rest_sheen_pending_count = 0;
    if (failed || !render_fast_sway_overlay_available(ctx)) return false;
    if (vig_ta != 242U && vig_ta != 0U) return false;
    rf_state_map_t *gm = &fast->glint_map;
    if (glint_ta && !rf_state_prepare(gm, glint_ta)) return false;
    if (np < 0 || np > 2) return false;
    rf_fast_layer_t layers[2];
    if (np > 0) {
        if (!rf_fast_layer_prepare(fast, np, layers)) return false;
        for (int i = 0; i < np; ++i) {
            if (layers[i].t->max_row_spans > 8u) return false;
        }
    }
    rf_fast_vig_t vig;
    if (!rf_fast_vig_prepare(fast, &vig)) return false;
    const uint64_t t0 = rf_now_us();
    rf_sway_overlay_apply(fast, fast->target, glint_ta, &vig, np, layers);
    fast->stats.sway_fuse_us += rf_since_us(t0);
    fast->stats.draws += (glint_ta ? 1u : 0u) + (uint32_t)np + 1u;
    fast->stats.scanned_px +=
        (uint32_t)RF_PLATE_PIXELS * ((glint_ta ? 1u : 0u) + 1u);
    fast->stats.blend_px += (uint32_t)RF_PLATE_PIXELS;
    fast->stats.fullscreen_ops += (glint_ta ? 2u : 1u);
    fast->stats.fullscreen_px +=
        (uint32_t)RF_PLATE_PIXELS * ((glint_ta ? 2u : 1u));
    return true;
}

static bool rf_fast_target_ready(const struct render_fast *fast, const uint16_t *mid)
{
    return fast->target && mid && ((uintptr_t)fast->target & 3u) == 0u &&
           ((uintptr_t)mid & 3u) == 0u && fast->tw == APP_RENDER_W &&
           fast->th == APP_RENDER_H && fast->stride == (size_t)APP_RENDER_W;
}

static void rf_fast_merge_init(rf_fast_merge_t *m, struct render_fast *fast, int np,
                               const rf_fast_layer_t *layers, const rf_fast_vig_t *vig,
                               const uint16_t *mid, int mode)
{
    memset(m, 0, sizeof(*m));
    m->fast = fast;
    m->target = fast->target;
    m->mid = mid;
    m->vig = *vig;
    m->la = &layers[0];
    m->lb = np == 2 ? &layers[1] : &layers[0];
    m->mode = mode;
    if (mode == 1) {
        m->P = fast->rest_prim_pixel_count;
        m->pix = fast->rest_prim_pixels;
        m->pbuf = fast->rest_prim_buf;
        m->pstate = fast->rest_prim_state;
        m->glint_id = fast->rest_prim_glint_id;
        m->glint_packed = fast->rest_prim_glint_packed;
        m->glint_table = fast->glint_map.table;
        m->pc = 0;
    } else if (mode == 2) {
        m->tick = fast->rest_tick_active;
        m->tick_ri = 0;
        m->tick_start = UINT32_MAX;
        m->tick_end = UINT32_MAX;
        m->tick_off = 0;
    }
}

static void rf_fast_steady_merge(struct render_fast *fast, int np,
                                 const rf_fast_layer_t *layers,
                                 const rf_fast_vig_t *vig)
{
    rf_fast_merge_t m;
    rf_fast_merge_init(&m, fast, np, layers, vig, fast->rest_mid_cur, 1);
    rf_fast_sweep(&m, np, layers);
}

static void rf_fast_plain_merge(struct render_fast *fast, int np,
                                const rf_fast_layer_t *layers,
                                const rf_fast_vig_t *vig, const uint16_t *mid)
{
    rf_fast_merge_t m;
    rf_fast_merge_init(&m, fast, np, layers, vig, mid, 0);
    rf_fast_sweep(&m, np, layers);
}

static void rf_fast_tick_merge(struct render_fast *fast, int np,
                               const rf_fast_layer_t *layers,
                               const rf_fast_vig_t *vig)
{
    rf_fast_merge_t m;
    rf_fast_merge_init(&m, fast, np, layers, vig, fast->rest_mid_cur, 2);
    rf_fast_sweep(&m, np, layers);
}

static void rf_rest_finish_prim_apply(struct render_fast *fast, bool apply_vig, unsigned ta)
{
    uint16_t *target = fast->target;
    const uint32_t P = fast->rest_prim_pixel_count;
    if (!P || !fast->rest_prim_buf || !fast->rest_prim_state ||
        !fast->rest_prim_pixels) {
        return;
    }
    const uint32_t *pix = fast->rest_prim_pixels;
    uint16_t *buf = fast->rest_prim_buf;
    uint8_t *state = fast->rest_prim_state;
    if (apply_vig && ta == 31U) {
        const uint16_t *gids = fast->rest_prim_glint_id;
        const uint8_t *vids = fast->rest_prim_vig_id;
        const uint32_t *packed_all = fast->rest_prim_glint_packed;
        const uint8_t *gtab = fast->glint_map.table;
        const uint16_t *vtab = fast->vig_map.table16;
        for (uint32_t s = 0; s < P; ++s) {
            const uint8_t st = state[s];
            state[s] = 0;
            if (!(st & 1u) || (st & 2u)) continue;
            uint16_t value = buf[s];
            const uint16_t gid = gids ? gids[s] : 0u;
            if (gid) {
                if (gid != RF_PRIM_GLINT_FALLBACK && gtab) {
                    value = rf_state_blend_px(
                        value, gtab + (size_t)(gid - 1u) * RF_STATE_TABLE_BYTES);
                } else {
                    const uint32_t packed = packed_all ? packed_all[s] : 0u;
                    if (packed) value = rf_overlay_blend_white(value, packed, 31U);
                }
            }
            const uint8_t vid = vids ? vids[s] : 0u;
            if (vid && vtab) {
                value = (uint16_t)rf_state_blend_px16(
                    value, vtab + (size_t)(vid - 1u) * RF_STATE_TABLE16_ENTRIES);
            }
            target[pix[s]] = value;
        }
        return;
    }
    for (uint32_t s = 0; s < P; ++s) {
        const uint8_t st = state[s];
        state[s] = 0;
        if (!(st & 1u) || (st & 2u)) continue;
        uint16_t value = rf_prim_apply_glint(fast, s, buf[s], ta);
        if (apply_vig) value = rf_prim_apply_vig_id(fast, s, value);
        target[pix[s]] = value;
    }
}

static void rf_rest_finish_steady_merge(struct render_fast *fast, int np,
                                        rf_sheen_iter_t *its)
{
    uint16_t *target = fast->target;
    const uint16_t *mid = fast->rest_mid_cur;
    const uint32_t P = fast->rest_prim_pixel_count;
    const uint32_t *pix = fast->rest_prim_pixels;
    uint16_t *buf = fast->rest_prim_buf;
    uint8_t *state = fast->rest_prim_state;
    if (!mid) return;
    uint32_t pc = 0;
    if (np > 0 && np <= 2) {
        rf_stream_t st[2];
        for (int i = 0; i < np; ++i) {
            rf_stream_init(&st[i], fast, i, fast->rest_sheen_pending);
        }
        if (np == 1) {
            rf_stream_t *a = &st[0];
            while (a->has) {
                const uint32_t idx = a->idx;
                while (pc < P && pix[pc] < idx) ++pc;
                uint16_t value;
                if (pc < P && pix[pc] == idx && (state[pc] & 1u)) {
                    value = rf_prim_apply_glint(fast, pc, buf[pc], 31U);
                    state[pc] |= 2u;
                } else {
                    value = mid[idx];
                }
                value = rf_stream_apply(a, value);
                value = rf_apply_vig_xy(fast, a->px, a->y, value);
                target[idx] = value;
                rf_stream_next(a);
            }
        } else {
            rf_stream_t *a = &st[0];
            rf_stream_t *b = &st[1];
            while (a->has || b->has) {
                const uint32_t ia = a->has ? a->idx : 0xFFFFFFFFu;
                const uint32_t ib = b->has ? b->idx : 0xFFFFFFFFu;
                const uint32_t idx = ia < ib ? ia : ib;
                while (pc < P && pix[pc] < idx) ++pc;
                uint16_t value;
                if (pc < P && pix[pc] == idx && (state[pc] & 1u)) {
                    value = rf_prim_apply_glint(fast, pc, buf[pc], 31U);
                    state[pc] |= 2u;
                } else {
                    value = mid[idx];
                }
                int x = 0, y = 0;
                if (ia == idx) {
                    value = rf_stream_apply(a, value);
                    x = a->px;
                    y = a->y;
                }
                if (ib == idx) {
                    value = rf_stream_apply(b, value);
                    if (ia != idx) {
                        x = b->px;
                        y = b->y;
                    }
                }
                value = rf_apply_vig_xy(fast, x, y, value);
                target[idx] = value;
                if (ia == idx) rf_stream_next(a);
                if (ib == idx) rf_stream_next(b);
            }
        }
    } else {
        for (;;) {
            bool any = false;
            uint32_t min = 0xFFFFFFFFu;
            for (int i = 0; i < np; ++i) {
                if (its[i].has && its[i].idx <= min) {
                    any = true;
                    min = its[i].idx;
                }
            }
            if (!any) break;
            while (pc < P && pix[pc] < min) ++pc;
            uint16_t value;
            if (pc < P && pix[pc] == min && (state[pc] & 1u)) {
                value = rf_prim_apply_glint(fast, pc, buf[pc], 31U);
                state[pc] |= 2u;
            } else {
                value = mid[min];
            }
            int vx = 0, vy = 0;
            bool got = false;
            for (int i = 0; i < np; ++i) {
                if (its[i].has && its[i].idx == min) {
                    value = rf_sheen_apply_px(&its[i], value);
                    if (!got) {
                        vx = its[i].x;
                        vy = its[i].y;
                        got = true;
                    }
                }
            }
            if (got) value = rf_apply_vig_xy(fast, vx, vy, value);
            target[min] = value;
            for (int i = 0; i < np; ++i) {
                if (its[i].has && its[i].idx == min) rf_sheen_iter_advance(&its[i]);
            }
        }
    }
}

/* REST_TAP finish: primitives (glints only, no vignette) are written to the
 * plate first, then queued sheen layers are applied sequentially in exact
 * draw order over the destination so overlaps compose naturally. */
static void rf_rest_finish_tap_merge(struct render_fast *fast, int np)
{
    const unsigned ta = fast->plate_glint_ta ? fast->plate_glint_ta : 41U;
    uint64_t t = rf_now_us();
    rf_rest_finish_prim_apply(fast, false, ta);
    fast->stats.finish_prim_us += rf_since_us(t);
    if (np > 0 && fast->plate_mid_cur) {
        t = rf_now_us();
        rf_sheen_apply_layers_target(fast, fast->target, fast->rest_sheen_pending, np);
        fast->stats.finish_merge_us += rf_since_us(t);
    }
}

static void rf_rest_finish_plain_merge(struct render_fast *fast, int np,
                                       rf_sheen_iter_t *its)
{
    uint16_t *target = fast->target;
    const uint16_t *mid = fast->plate_mid_cur;
    if (!mid) return;
    if (np > 0 && np <= 2) {
        rf_stream_t st[2];
        for (int i = 0; i < np; ++i) {
            rf_stream_init(&st[i], fast, i, fast->rest_sheen_pending);
        }
        if (np == 1) {
            rf_stream_t *a = &st[0];
            while (a->has) {
                const uint32_t idx = a->idx;
                uint16_t value = mid[idx];
                value = rf_stream_apply(a, value);
                value = rf_apply_vig_xy(fast, a->px, a->y, value);
                target[idx] = value;
                rf_stream_next(a);
            }
        } else {
            rf_stream_t *a = &st[0];
            rf_stream_t *b = &st[1];
            while (a->has || b->has) {
                const uint32_t ia = a->has ? a->idx : 0xFFFFFFFFu;
                const uint32_t ib = b->has ? b->idx : 0xFFFFFFFFu;
                const uint32_t idx = ia < ib ? ia : ib;
                uint16_t value = mid[idx];
                int x = 0, y = 0;
                if (ia == idx) {
                    value = rf_stream_apply(a, value);
                    x = a->px;
                    y = a->y;
                }
                if (ib == idx) {
                    value = rf_stream_apply(b, value);
                    if (ia != idx) {
                        x = b->px;
                        y = b->y;
                    }
                }
                value = rf_apply_vig_xy(fast, x, y, value);
                target[idx] = value;
                if (ia == idx) rf_stream_next(a);
                if (ib == idx) rf_stream_next(b);
            }
        }
        return;
    }
    for (;;) {
        bool any = false;
        uint32_t min = 0xFFFFFFFFu;
        for (int i = 0; i < np; ++i) {
            if (its[i].has && its[i].idx <= min) {
                any = true;
                min = its[i].idx;
            }
        }
        if (!any) break;
        uint16_t value = mid[min];
        int vx = 0, vy = 0;
        bool got = false;
        for (int i = 0; i < np; ++i) {
            if (its[i].has && its[i].idx == min) {
                value = rf_sheen_apply_px(&its[i], value);
                if (!got) {
                    vx = its[i].x;
                    vy = its[i].y;
                    got = true;
                }
            }
        }
        if (got) value = rf_apply_vig_xy(fast, vx, vy, value);
        target[min] = value;
        for (int i = 0; i < np; ++i) {
            if (its[i].has && its[i].idx == min) rf_sheen_iter_advance(&its[i]);
        }
    }
}

/* ---------------- probe v3: production merge kernel self-check ---------- */

static void rf_probe_fill565(uint16_t *p, size_t n, uint32_t seed)
{
    for (size_t i = 0; i < n; ++i) {
        const uint32_t x = (uint32_t)i * 1664525u + seed * 977u;
        p[i] = (uint16_t)(x ^ (x >> 16));
    }
}

static unsigned rf_probe_diff565(uint16_t a, uint16_t b)
{
    if (a == b) return 0u;
    const unsigned ar = (unsigned)((a >> 11) & 31u), br = (unsigned)((b >> 11) & 31u);
    const unsigned ag = (unsigned)((a >> 5) & 63u), bg = (unsigned)((b >> 5) & 63u);
    const unsigned ab = (unsigned)(a & 31u), bb = (unsigned)(b & 31u);
    unsigned dr = ar > br ? ar - br : br - ar;
    unsigned dg = ag > bg ? ag - bg : bg - ag;
    unsigned db = ab > bb ? ab - bb : bb - ab;
    dr = (dr << 3) | (dr >> 2);
    dg = (dg << 2) | (dg >> 4);
    db = (db << 3) | (db >> 2);
    if (dg > dr) dr = dg;
    if (db > dr) dr = db;
    return dr;
}

static void rf_probe_table_shift(const rf_sheen_table_t *t, int cx, int cy,
                                 int *sx, int *sy)
{
    int minx = 32767, maxx = -32768, miny = 32767, maxy = -32768;
    for (uint32_t i = 0; i < t->span_count; ++i) {
        const rf_sheen_span_t *sp = &t->spans[i];
        if (sp->x0 < minx) minx = sp->x0;
        const int ex = (int)sp->x0 + (int)sp->count - 1;
        if (ex > maxx) maxx = ex;
        if ((int)sp->y < miny) miny = (int)sp->y;
        if ((int)sp->y > maxy) maxy = (int)sp->y;
    }
    *sx = cx - ((minx + maxx) >> 1);
    *sy = cy - ((miny + maxy) >> 1);
}

bool render_fast_probe_rest_merge_v2(render_ctx_t *ctx, uint16_t *target, int mode,
                                     uint32_t iters,
                                     render_fast_probe_merge_result_t *out)
{
    if (out) memset(out, 0, sizeof(*out));
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !target || !out || (mode != 0 && mode != 1) || !iters) return false;
    const size_t pixels = RF_PLATE_PIXELS;
    if (!fast->rest_ready || !fast->rest_mid_cur) return false;
    if (!fast->sheen_tables[0].valid || !fast->sheen_tables[1].valid ||
        !fast->sheen_tables[0].pix_count || !fast->sheen_tables[1].pix_count) {
        return false;
    }
    rf_fast_vig_t vig;
    if (!rf_fast_vig_prepare(fast, &vig)) return false;

    const uint32_t P = fast->rest_prim_pixel_count;
    const rf_rest_tick_t *tick = NULL;
    if (mode == 0) {
        if (!P || !fast->rest_prim_pixels || !fast->rest_prim_glint_id ||
            !fast->rest_prim_vig_id || !fast->glint_map.valid ||
            !fast->glint_map.table || !fast->vig_map.valid ||
            !fast->vig_map.table16) {
            return false;
        }
        if (!rf_state_prepare(&fast->glint_map, 31U)) return false;
    } else {
        for (int i = 0; i < fast->rest_tick_count; ++i) {
            const rf_rest_tick_t *t = &fast->rest_ticks[i];
            if (!t->valid || !t->runs || !t->run_count || !t->mid ||
                !t->final_bits || !t->count) {
                continue;
            }
            if (!tick || t->count > tick->count) tick = t;
        }
        if (!tick) return false;
    }

    const rf_sheen_table_t *t0 = &fast->sheen_tables[0];
    const rf_sheen_table_t *t1 = &fast->sheen_tables[1];
    int sx0 = 0, sy0 = 0, sx1 = 0, sy1 = 0;
    rf_probe_table_shift(t0, 240, 240, &sx0, &sy0);
    rf_probe_table_shift(t1, 240, 258, &sx1, &sy1);

    uint16_t *ref_target = (uint16_t *)rf_psram_aligned_alloc(pixels * sizeof(uint16_t));
    uint8_t *synth_state = NULL;
    uint16_t *synth_buf = NULL;
    if (!ref_target) return false;
    if (mode == 0) {
        synth_state = (uint8_t *)rf_psram_alloc(P);
        synth_buf = (uint16_t *)rf_psram_alloc((size_t)P * sizeof(uint16_t));
        if (!synth_state || !synth_buf) {
            rf_psram_free(ref_target);
            if (synth_state) rf_psram_free(synth_state);
            if (synth_buf) rf_psram_free(synth_buf);
            return false;
        }
        for (uint32_t s = 0; s < P; ++s) {
            const uint32_t x = s * 37u + 0x9e3779b9u;
            synth_buf[s] = (uint16_t)(x ^ (x >> 16));
        }
    }

    uint16_t *const saved_target = fast->target;
    const size_t saved_stride = fast->stride;
    const int saved_tw = fast->tw, saved_th = fast->th;
    rf_sheen_pending_t saved_pending[RF_REST_MAX_SHEEN_PENDING];
    memcpy(saved_pending, fast->rest_sheen_pending, sizeof(saved_pending));
    const int saved_pending_count = fast->rest_sheen_pending_count;
    uint16_t *const saved_pbuf = fast->rest_prim_buf;
    uint8_t *const saved_pstate = fast->rest_prim_state;
    const rf_rest_tick_t *const saved_tick = fast->rest_tick_active;

    fast->target = ref_target;
    fast->stride = (size_t)APP_RENDER_W;
    fast->tw = APP_RENDER_W;
    fast->th = APP_RENDER_H;
    fast->rest_sheen_pending[0].table = 0;
    fast->rest_sheen_pending[0].shift_x = sx0;
    fast->rest_sheen_pending[0].shift_y = sy0;
    fast->rest_sheen_pending[0].ta = 23U;
    fast->rest_sheen_pending[1].table = 1;
    fast->rest_sheen_pending[1].shift_x = sx1;
    fast->rest_sheen_pending[1].shift_y = sy1;
    fast->rest_sheen_pending[1].ta = 16U;
    fast->rest_sheen_pending_count = 2;
    fast->rest_prim_buf = synth_buf;
    fast->rest_prim_state = synth_state;
    fast->rest_tick_active = tick;

    rf_fast_layer_t layers[2];
    bool ok = false;
    if (!rf_fast_layer_prepare(fast, 2, layers)) goto done;

    rf_probe_fill565(target, pixels, 0x5151u);
    rf_probe_fill565(ref_target, pixels, 0x5151u);
    if (mode == 0) {
        for (uint32_t s = 0; s < P; ++s) {
            synth_state[s] = ((s % 17u) != 0u) ? 1u : 0u;
        }
        fast->target = ref_target;
        rf_rest_finish_steady_merge(fast, 2, NULL);
        rf_rest_finish_prim_apply(fast, true, 31U);
        fast->target = target;
        for (uint32_t s = 0; s < P; ++s) {
            synth_state[s] = ((s % 17u) != 0u) ? 1u : 0u;
        }
        rf_fast_steady_merge(fast, 2, layers, &vig);
        rf_rest_finish_prim_apply(fast, true, 31U);
    } else {
        fast->rest_tick_active = tick;
        fast->target = ref_target;
        rf_rest_finish_tick_merge(fast, 2, NULL);
        fast->target = target;
        rf_fast_tick_merge(fast, 2, layers, &vig);
    }

    uint32_t mismatches = 0, max_err = 0;
    for (size_t i = 0; i < pixels; ++i) {
        if (target[i] != ref_target[i]) {
            ++mismatches;
            const unsigned d = rf_probe_diff565(target[i], ref_target[i]);
            if (d > max_err) max_err = d;
        }
    }

    for (uint32_t it = 0; it < iters; ++it) {
        if (mode == 0) {
            for (uint32_t s = 0; s < P; ++s) {
                synth_state[s] = ((s % 17u) != 0u) ? 1u : 0u;
            }
        }
        const uint64_t t0 = rf_now_us();
        if (mode == 0) {
            rf_fast_steady_merge(fast, 2, layers, &vig);
            rf_rest_finish_prim_apply(fast, true, 31U);
        } else {
            rf_fast_tick_merge(fast, 2, layers, &vig);
        }
        const uint64_t t1 = rf_now_us();
        uint64_t delta = t1 >= t0 ? t1 - t0 : 0;
        if (delta > UINT32_MAX) delta = UINT32_MAX;
        const uint32_t us = (uint32_t)delta;
        if (it == 0 || us < out->min_us) out->min_us = us;
        if (us > out->max_us) out->max_us = us;
        out->sum_us += us;
    }
    out->iters = iters;
    out->avg_us = (uint32_t)((out->sum_us + iters / 2u) / iters);
    out->mismatches = mismatches;
    out->max_err = max_err;
    out->pixels = (uint32_t)pixels;
    out->aux0 = mode == 0 ? P : tick->count;
    out->aux1 = mode == 0 ? (t0->pix_count + t1->pix_count)
                          : tick->run_count;
    out->ok = mismatches == 0;
    ok = true;

done:
    fast->target = saved_target;
    fast->stride = saved_stride;
    fast->tw = saved_tw;
    fast->th = saved_th;
    memcpy(fast->rest_sheen_pending, saved_pending, sizeof(saved_pending));
    fast->rest_sheen_pending_count = saved_pending_count;
    fast->rest_prim_buf = saved_pbuf;
    fast->rest_prim_state = saved_pstate;
    fast->rest_tick_active = saved_tick;
    rf_psram_free(ref_target);
    if (synth_state) rf_psram_free(synth_state);
    if (synth_buf) rf_psram_free(synth_buf);
    return ok;
}

static inline uint16_t rf_probe_pat565(size_t i, uint32_t seed)
{
    const uint32_t x = (uint32_t)i * 1664525u + seed * 977u;
    return (uint16_t)(x ^ (x >> 16));
}

static inline uint16_t rf_probe_petal_blend(uint16_t dst, uint16_t src,
                                            unsigned raw_a, unsigned tr,
                                            unsigned tg, unsigned tb, unsigned ta)
{
    if (raw_a == 255U && ta == 255U) return rf_tint565(src, tr, tg, tb);
    const unsigned a = raw_a * ta;
    const unsigned inverse = 65025U - a;
    unsigned sr = (src >> 11) & 31U, sg = (src >> 5) & 63U, sb = src & 31U;
    unsigned dr = (dst >> 11) & 31U, dg = (dst >> 5) & 63U, db = dst & 31U;
    sr = (sr << 3) | (sr >> 2);
    sg = (sg << 2) | (sg >> 4);
    sb = (sb << 3) | (sb >> 2);
    dr = (dr << 3) | (dr >> 2);
    dg = (dg << 2) | (dg >> 4);
    db = (db << 3) | (db >> 2);
    const unsigned r = (sr * tr * a + dr * 255U * inverse) / 16581375U;
    const unsigned g = (sg * tg * a + dg * 255U * inverse) / 16581375U;
    const unsigned b = (sb * tb * a + db * 255U * inverse) / 16581375U;
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static void rf_petal_bounds(const rf_petal_table_t *t, int *minx, int *miny,
                            int *maxx, int *maxy)
{
    int x0 = 32767, x1 = -32768, y0 = 32767, y1 = -32768;
    for (uint32_t i = 0; i < t->span_count; ++i) {
        const rf_sheen_span_t *sp = &t->spans[i];
        if (sp->x0 < x0) x0 = sp->x0;
        const int e = (int)sp->x0 + (int)sp->count - 1;
        if (e > x1) x1 = e;
        if ((int)sp->y < y0) y0 = sp->y;
        if ((int)sp->y > y1) y1 = sp->y;
    }
    *minx = x0;
    *maxx = x1;
    *miny = y0;
    *maxy = y1;
}

bool render_fast_probe_sway_fuse(render_ctx_t *ctx, uint16_t *target,
                                 uint32_t iters,
                                 render_fast_probe_merge_result_t *out)
{
    return render_fast_probe_sway_ablate(ctx, target, 3, iters, out);
}

bool render_fast_probe_sway_ablate(render_ctx_t *ctx, uint16_t *target, int level,
                                   uint32_t iters,
                                   render_fast_probe_merge_result_t *out)
{
    if (out) memset(out, 0, sizeof(*out));
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !target || !out || !iters || (uint32_t)iters > 10000u ||
        level < 0 || level > 3) {
        return false;
    }
    if (!fast->active || ctx->coverage_mode || fast->rest_pass || fast->suppress ||
        fast->bake || fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W) {
        return false;
    }
    const rf_state_map_t *gm = &fast->glint_map;
    const rf_state_map_t *vm = &fast->vig_map;
    if (!gm->valid || !gm->wide || gm->w != APP_RENDER_W || gm->h != APP_RENDER_H ||
        !gm->map || !gm->table || !gm->states || !gm->state_count ||
        !vm->valid || vm->wide || vm->w != APP_RENDER_W / 2 ||
        vm->h != APP_RENDER_H / 2 || !vm->map || !vm->table16 || !vm->states ||
        !vm->state_count || vm->table_states != vm->state_count || vm->rare_count ||
        fast->vig_w != APP_RENDER_W / 2 || fast->vig_h != APP_RENDER_H / 2 ||
        !fast->soft_map.valid) {
        return false;
    }
    const rf_sheen_table_t *st0 = &fast->sheen_tables[0];
    const rf_sheen_table_t *st1 = &fast->sheen_tables[1];
    if (!st0->valid || !st1->valid || !st0->pix_count || !st1->pix_count ||
        !st0->state_count || !st1->state_count || !st0->states || !st1->states ||
        !st0->blend_table || !st1->blend_table) {
        return false;
    }
    rf_sheen_pending_t saved_pending[RF_REST_MAX_SHEEN_PENDING];
    memcpy(saved_pending, fast->rest_sheen_pending, sizeof(saved_pending));
    const int saved_pending_count = fast->rest_sheen_pending_count;
    uint16_t *const saved_target = fast->target;
    const size_t saved_stride = fast->stride;
    const int saved_tw = fast->tw, saved_th = fast->th;
    const bool saved_active = fast->active;
    const bool saved_rest = fast->rest_pass, saved_suppress = fast->suppress;
    const bool saved_bake = fast->bake;
    const bool saved_coverage = ctx->coverage_mode;
    const bool saved_sheen_cap = fast->sway_sheen_capture;
    const bool saved_sheen_fail = fast->sway_capture_failed;
    const bool saved_petal_cap = fast->sway_petal_capture;
    const bool saved_petal_fail = fast->sway_petal_failed;
    const int saved_petal_count = fast->sway_petal_pending_count;
    const render_fast_stats_t saved_stats = fast->stats;
    ctx->coverage_mode = false;
    int sx0 = 0, sy0 = 0, sx1 = 0, sy1 = 0;
    rf_probe_table_shift(st0, 240, 240, &sx0, &sy0);
    rf_probe_table_shift(st1, 240, 258, &sx1, &sy1);
    fast->rest_sheen_pending[0].table = 0;
    fast->rest_sheen_pending[0].shift_x = sx0;
    fast->rest_sheen_pending[0].shift_y = sy0;
    fast->rest_sheen_pending[0].ta = 23U;
    fast->rest_sheen_pending[1].table = 1;
    fast->rest_sheen_pending[1].shift_x = sx1;
    fast->rest_sheen_pending[1].shift_y = sy1;
    fast->rest_sheen_pending[1].ta = 16U;
    fast->sway_petal_capture = false;
    fast->sway_petal_failed = false;
    fast->sway_petal_pending_count = 0;
    bool ok = false;
    uint16_t *ref_target = NULL;
    uint32_t mismatches = 0, max_err = 0;
    const float pcx = 240.0f, pcy = 232.0f, psize = 552.0f, prot = -3.0f;
    rf_fast_layer_t layers[2];
    if (!rf_fast_layer_prepare(fast, 2, layers)) goto done;
    if (layers[0].t->max_row_spans > 8u || layers[1].t->max_row_spans > 8u) goto done;
    if (!rf_state_prepare(&fast->glint_map, 41U)) goto done;
    rf_fast_vig_t vig;
    if (!rf_fast_vig_prepare(fast, &vig)) goto done;
    if (gm->rare_total && !gm->rare_direct) goto done;
    ref_target = (uint16_t *)rf_psram_aligned_alloc(RF_PLATE_PIXELS * sizeof(uint16_t));
    if (!ref_target) goto done;

    /* Reference: production pose+soft, then the requested layers in exact
     * Engine order (glints(41), sheen(2), vignette(242)). */
    fast->target = ref_target;
    fast->stride = (size_t)APP_RENDER_W;
    fast->tw = APP_RENDER_W;
    fast->th = APP_RENDER_H;
    fast->active = true;
    fast->rest_pass = false;
    fast->suppress = false;
    fast->bake = false;
    if (!render_fast_sway_base(ctx, pcx, pcy, psize, prot, 242U)) goto done;
    if (level >= 1) {
        rf_state_scan_fullscreen(&fast->glint_map, ref_target, APP_RENDER_W, 0, 0,
                                 APP_RENDER_W, APP_RENDER_H, false, NULL, NULL, 41U);
    }
    if (level >= 2) {
        if (level >= 3) {
            fast->rest_sheen_pending_count = 2;
            rf_sheen_apply_layers_target(fast, ref_target, fast->rest_sheen_pending, 2);
        }
        rf_state_scan_fullscreen(&fast->vig_map, ref_target, APP_RENDER_W, 0, 0,
                                 APP_RENDER_W, APP_RENDER_H, true, NULL, NULL, 242U);
    }

    /* Actual: the requested prefix of the fused kernel. */
    fast->target = target;
    fast->stride = (size_t)APP_RENDER_W;
    fast->tw = APP_RENDER_W;
    fast->th = APP_RENDER_H;
    fast->active = true;
    fast->rest_pass = false;
    fast->suppress = false;
    fast->bake = false;
    rf_probe_fill565(target, RF_PLATE_PIXELS, 0x7a11u);
    fast->sway_sheen_capture = true;
    fast->sway_capture_failed = false;
    fast->rest_sheen_pending_count = level >= 3 ? 2 : 0;
    if (!rf_sway_full_finish_impl(ctx, pcx, pcy, psize, prot, 242U, 41U, 242U,
                                  level)) {
        goto done;
    }
    for (size_t i = 0; i < RF_PLATE_PIXELS; ++i) {
        if (target[i] != ref_target[i]) {
            ++mismatches;
            const unsigned d = rf_probe_diff565(target[i], ref_target[i]);
            if (d > max_err) max_err = d;
        }
    }
    for (uint32_t it = 0; it < iters; ++it) {
        fast->sway_petal_capture = false;
        fast->sway_petal_failed = false;
        fast->sway_petal_pending_count = 0;
        fast->sway_sheen_capture = true;
        fast->sway_capture_failed = false;
        fast->rest_sheen_pending_count = level >= 3 ? 2 : 0;
        const uint64_t t0 = rf_now_us();
        const bool ran = rf_sway_full_finish_impl(ctx, pcx, pcy, psize, prot, 242U,
                                                  41U, 242U, level);
        const uint64_t t1 = rf_now_us();
        if (!ran) break;
        uint64_t delta = t1 >= t0 ? t1 - t0 : 0;
        if (delta > UINT32_MAX) delta = UINT32_MAX;
        const uint32_t us = (uint32_t)delta;
        if (out->iters == 0 || us < out->min_us) out->min_us = us;
        if (us > out->max_us) out->max_us = us;
        out->sum_us += us;
        out->iters++;
    }
    out->avg_us = out->iters ? (uint32_t)((out->sum_us + out->iters / 2u) / out->iters) : 0u;
    out->mismatches = mismatches;
    out->max_err = max_err;
    out->pixels = (uint32_t)RF_PLATE_PIXELS;
    out->aux0 = gm->state_count;
    out->aux1 = vm->state_count;
    out->ok = mismatches == 0 && out->iters == iters;
    ok = true;

done:
    fast->target = saved_target;
    fast->stride = saved_stride;
    fast->tw = saved_tw;
    fast->th = saved_th;
    fast->active = saved_active;
    fast->rest_pass = saved_rest;
    fast->suppress = saved_suppress;
    fast->bake = saved_bake;
    ctx->coverage_mode = saved_coverage;
    fast->sway_sheen_capture = saved_sheen_cap;
    fast->sway_capture_failed = saved_sheen_fail;
    fast->sway_petal_capture = saved_petal_cap;
    fast->sway_petal_failed = saved_petal_fail;
    fast->sway_petal_pending_count = saved_petal_count;
    fast->stats = saved_stats;
    if (ref_target) rf_psram_free(ref_target);
    memcpy(fast->rest_sheen_pending, saved_pending, sizeof(saved_pending));
    fast->rest_sheen_pending_count = saved_pending_count;
    return ok;
}

bool render_fast_probe_sway_petal(render_ctx_t *ctx, uint16_t *target,
                                  uint32_t iters,
                                  render_fast_probe_merge_result_t *out)
{
    if (out) memset(out, 0, sizeof(*out));
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !target || !out || !iters || (uint32_t)iters > 10000u) return false;
    if (!fast->active || ctx->coverage_mode || !fast->petal_tables_ready) return false;
    int best = -1;
    uint32_t best_px = 0, valid_count = 0, total_px = 0;
    for (int i = 0; i < RF_PETAL_TABLE_COUNT; ++i) {
        const rf_petal_table_t *t = &fast->petal_tables[i];
        if (!t->valid || !t->spans || !t->span_count || !t->rgb || !t->alpha ||
            !t->pix_count) {
            continue;
        }
        valid_count++;
        total_px += t->pix_count;
        if (t->pix_count > best_px) {
            best_px = t->pix_count;
            best = i;
        }
    }
    if (best < 0) return false;
    uint16_t *saved_target = fast->target;
    const size_t saved_stride = fast->stride;
    const int saved_tw = fast->tw, saved_th = fast->th;
    const render_fast_stats_t saved_stats = fast->stats;
    fast->target = target;
    fast->stride = (size_t)APP_RENDER_W;
    fast->tw = APP_RENDER_W;
    fast->th = APP_RENDER_H;
    uint32_t mismatches = 0, max_err = 0;
    uint32_t checked_px = 0;
    bool ok = true;
    for (int ti = 0; ti < RF_PETAL_TABLE_COUNT; ++ti) {
        const rf_petal_table_t *t = &fast->petal_tables[ti];
        if (!t->valid || !t->spans || !t->span_count || !t->rgb || !t->alpha ||
            !t->pix_count) {
            continue;
        }
        int minx, miny, maxx, maxy;
        rf_petal_bounds(t, &minx, &miny, &maxx, &maxy);
        const int sx = 240 - ((minx + maxx) >> 1);
        const int sy = 240 - ((miny + maxy) >> 1);
        const unsigned ta = (ti & 1) ? 255U : 230U;
        const uint32_t seed = 0x3c00u + (uint32_t)ti * 17u;
        rf_probe_fill565(target, RF_PLATE_PIXELS, seed);
        rf_petal_table_apply(fast, t, sx, sy, ta);
        for (uint32_t si = 0; si < t->span_count; ++si) {
            const rf_sheen_span_t *sp = &t->spans[si];
            const int y = (int)sp->y + sy;
            if (y < 0 || y >= APP_RENDER_H) continue;
            const int xa0 = (int)sp->x0 + sx;
            int k0 = 0, k1 = (int)sp->count;
            if (xa0 < 0) k0 = -xa0;
            if (xa0 + k1 > APP_RENDER_W) k1 = APP_RENDER_W - xa0;
            if (k0 >= k1) continue;
            for (int k = k0; k < k1; ++k) {
                const size_t idx = (size_t)y * APP_RENDER_W + (size_t)(xa0 + k);
                const uint16_t init = rf_probe_pat565(idx, seed);
                const uint32_t off = sp->off + (uint32_t)k;
                const uint16_t exp = rf_probe_petal_blend(
                    init, t->rgb[off], t->alpha[off], t->tint_r, t->tint_g,
                    t->tint_b, ta);
                const uint16_t got = target[idx];
                if (got != exp) {
                    mismatches++;
                    const unsigned d = rf_probe_diff565(got, exp);
                    if (d > max_err) max_err = d;
                }
                checked_px++;
            }
        }
    }
    const rf_petal_table_t *bt = &fast->petal_tables[best];
    int bminx, bminy, bmaxx, bmaxy;
    rf_petal_bounds(bt, &bminx, &bminy, &bmaxx, &bmaxy);
    const int bsx = 240 - ((bminx + bmaxx) >> 1);
    const int bsy = 240 - ((bminy + bmaxy) >> 1);
    rf_probe_fill565(target, RF_PLATE_PIXELS, 0x5e00u);
    for (uint32_t it = 0; it < iters; ++it) {
        const uint64_t t0 = rf_now_us();
        rf_petal_table_apply(fast, bt, bsx, bsy, 230U);
        const uint64_t t1 = rf_now_us();
        uint64_t delta = t1 >= t0 ? t1 - t0 : 0;
        if (delta > UINT32_MAX) delta = UINT32_MAX;
        const uint32_t us = (uint32_t)delta;
        if (it == 0 || us < out->min_us) out->min_us = us;
        if (us > out->max_us) out->max_us = us;
        out->sum_us += us;
        out->iters++;
    }
    fast->target = saved_target;
    fast->stride = saved_stride;
    fast->tw = saved_tw;
    fast->th = saved_th;
    fast->stats = saved_stats;
    out->avg_us = out->iters ? (uint32_t)((out->sum_us + out->iters / 2u) / out->iters) : 0u;
    out->mismatches = mismatches;
    out->max_err = max_err;
    out->pixels = checked_px;
    out->aux0 = valid_count;
    out->aux1 = bt->pix_count;
    out->ok = ok && mismatches == 0 && checked_px > 0;
    (void)total_px;
    return true;
}

bool render_fast_probe_glint_rare(render_ctx_t *ctx, uint16_t *target,
                                  uint32_t iters,
                                  render_fast_probe_merge_result_t *out)
{
    if (out) memset(out, 0, sizeof(*out));
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !target || !out || !iters || (uint32_t)iters > 10000u) return false;
    rf_state_map_t *gm = &fast->glint_map;
    if (!fast->active || ctx->coverage_mode || !gm->valid || !gm->wide ||
        gm->w != APP_RENDER_W || gm->h != APP_RENDER_H || !gm->map ||
        !gm->table_id0 || !gm->rare_packed_all || !gm->rare_all ||
        gm->table_states != gm->state_count || !gm->table_states ||
        (gm->rare_total && !gm->rare_direct)) {
        return false;
    }
    if (!rf_state_prepare(gm, 41U)) return false;
    const uint16_t *const gmap = (const uint16_t *)gm->map;
    const uint32_t *const rare_packed = gm->rare_packed_all;
    const uint32_t gts = rf_state_table_cap(gm);
    const uint32_t rare_all = gm->rare_all;
    if (gts >= rare_all) return false;
    const uint32_t rare_count = rare_all - gts;
    uint32_t rare_px = 0;
    for (uint32_t i = 0; i < RF_PLATE_PIXELS; ++i) {
        const uint32_t id = gmap[i];
        if (id <= gts || id > rare_all) continue;
        ++rare_px;
    }
    if (!rare_px) return false;
    rf_probe_fill565(target, RF_PLATE_PIXELS, 0x6e11u);
    uint32_t mismatches = 0, max_err = 0;
    for (uint32_t i = 0; i < RF_PLATE_PIXELS; ++i) {
        const uint32_t id = gmap[i];
        if (id <= gts || id > rare_all) continue;
        const uint32_t pk = rare_packed[id - 1u];
        const uint32_t packed =
            rf_pack_overlay((uint16_t)(pk & 0xffffu), pk >> 24);
        const uint16_t exp =
            rf_overlay_blend_white(target[i], packed, 41U);
        const uint16_t got =
            (uint16_t)rf_blend_white_packed_a(target[i], pk, 41U);
        if (got != exp) {
            ++mismatches;
            const unsigned d = rf_probe_diff565(got, exp);
            if (d > max_err) max_err = d;
        }
    }
    for (uint32_t it = 0; it < iters; ++it) {
        const uint64_t t0 = rf_now_us();
        for (uint32_t i = 0; i < RF_PLATE_PIXELS; ++i) {
            const uint32_t id = gmap[i];
            if (id <= gts || id > rare_all) continue;
            target[i] = (uint16_t)rf_blend_white_packed_a(
                target[i], rare_packed[id - 1u], 41U);
        }
        const uint64_t t1 = rf_now_us();
        uint64_t delta = t1 >= t0 ? t1 - t0 : 0;
        if (delta > UINT32_MAX) delta = UINT32_MAX;
        const uint32_t us = (uint32_t)delta;
        if (out->iters == 0 || us < out->min_us) out->min_us = us;
        if (us > out->max_us) out->max_us = us;
        out->sum_us += us;
        out->iters++;
    }
    out->avg_us = out->iters
        ? (uint32_t)((out->sum_us + out->iters / 2u) / out->iters) : 0u;
    out->mismatches = mismatches;
    out->max_err = max_err;
    out->pixels = rare_px;
    out->aux0 = gts;
    out->aux1 = rare_count;
    out->ok = mismatches == 0 && out->iters == iters;
    return true;
}

void render_fast_rest_finish(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->rest_pass) return;
    const uint64_t t0 = rf_now_us();
    const int np = fast->rest_sheen_pending_count;
    const int mode = fast->plate_mode;
    rf_sheen_iter_t its[RF_REST_MAX_SHEEN_PENDING];
    bool have_its = false;
    if (mode == RF_PLATE_REST_TAP) {
        if (fast->tap_deferred) {
            fast->rest_tick_active = NULL;
            fast->rest_pass = false;
            fast->plate_mode = RF_PLATE_NONE;
            return;
        }
        const unsigned ta = fast->plate_glint_ta ? fast->plate_glint_ta : 41U;
        const uint64_t tp = rf_now_us();
        if (fast->glint_map.valid && fast->rest_prim_pixel_count &&
            fast->rest_prim_glint_id) {
            (void)rf_state_prepare(&fast->glint_map, ta);
        }
        fast->stats.finish_prep_us += rf_since_us(tp);
        rf_rest_finish_tap_merge(fast, np);
    } else if (mode == RF_PLATE_REST) {
        const bool tick_mode = fast->rest_tick_active != NULL;
        rf_fast_layer_t layers[2];
        rf_fast_vig_t vig;
        bool vig_fast = false;
        bool layers_ok = false;
        const uint64_t tp = rf_now_us();
        if (!tick_mode && fast->glint_map.valid && fast->rest_prim_pixel_count &&
            fast->rest_prim_glint_id) {
            (void)rf_state_prepare(&fast->glint_map, 31U);
        }
        if (np > 0) {
            if (fast->vig_map.valid && fast->vig_map.map && fast->vig_map.table16 &&
                fast->vig_map.states && fast->vig_map.state_count) {
                if (rf_state_prepare(&fast->vig_map, 242U)) {
                    vig_fast = rf_fast_vig_prepare(fast, &vig);
                }
            }
            if (np <= 2) {
                layers_ok = rf_fast_layer_prepare(fast, np, layers);
            } else {
                rf_sheen_iters_init(fast, its, fast->rest_sheen_pending, np);
                have_its = true;
            }
        }
        fast->stats.finish_prep_us += rf_since_us(tp);
        const uint64_t tm = rf_now_us();
        if (tick_mode) {
            if (np > 0) {
                if (np <= 2 && layers_ok && vig_fast &&
                    rf_fast_target_ready(fast, fast->rest_mid_cur)) {
                    rf_fast_tick_merge(fast, np, layers, &vig);
                } else if (np > 2) {
                    rf_rest_finish_tick_merge(fast, np, its);
                } else {
                    rf_rest_finish_tick_merge(fast, np, NULL);
                }
            }
            fast->stats.finish_merge_us += rf_since_us(tm);
        } else {
            if (np > 0) {
                if (np <= 2 && layers_ok && vig_fast &&
                    rf_fast_target_ready(fast, fast->rest_mid_cur) &&
                    (fast->rest_prim_pixel_count == 0 ||
                     (fast->rest_prim_pixels && fast->rest_prim_buf &&
                      fast->rest_prim_state))) {
                    rf_fast_steady_merge(fast, np, layers, &vig);
                } else if (np > 2) {
                    rf_rest_finish_steady_merge(fast, np, its);
                } else {
                    rf_rest_finish_steady_merge(fast, np, NULL);
                }
            }
            fast->stats.finish_merge_us += rf_since_us(tm);
            const uint64_t tprim = rf_now_us();
            rf_rest_finish_prim_apply(fast, true, 31U);
            fast->stats.finish_prim_us += rf_since_us(tprim);
        }
    } else if (np > 0) {
        rf_fast_layer_t layers[2];
        rf_fast_vig_t vig;
        bool vig_fast = false;
        bool layers_ok = false;
        const uint64_t tp = rf_now_us();
        if (fast->vig_map.valid && fast->vig_map.map && fast->vig_map.table16 &&
            fast->vig_map.states && fast->vig_map.state_count) {
            if (rf_state_prepare(&fast->vig_map, 242U)) {
                vig_fast = rf_fast_vig_prepare(fast, &vig);
            }
        }
        if (np <= 2) {
            layers_ok = rf_fast_layer_prepare(fast, np, layers);
        } else {
            rf_sheen_iters_init(fast, its, fast->rest_sheen_pending, np);
            have_its = true;
        }
        fast->stats.finish_prep_us += rf_since_us(tp);
        const uint64_t tm = rf_now_us();
        if (np <= 2 && layers_ok && vig_fast &&
            rf_fast_target_ready(fast, fast->plate_mid_cur)) {
            rf_fast_plain_merge(fast, np, layers, &vig, fast->plate_mid_cur);
        } else if (np > 2) {
            rf_rest_finish_plain_merge(fast, np, have_its ? its : NULL);
        } else {
            rf_rest_finish_plain_merge(fast, np, NULL);
        }
        fast->stats.finish_merge_us += rf_since_us(tm);
    }
    fast->rest_sheen_pending_count = 0;
    fast->rest_tick_active = NULL;
    fast->rest_pass = false;
    fast->plate_mode = RF_PLATE_NONE;
    fast->plate_mid_cur = NULL;
    fast->stats.finish_us += rf_since_us(t0);
}

void render_fast_set_suppress(render_ctx_t *ctx, bool suppress)
{
    if (ctx && ctx->fast) ctx->fast->suppress = suppress;
}

bool render_fast_blit_suppressed(const render_ctx_t *ctx)
{
    return ctx && ctx->fast && ctx->fast->suppress;
}

/* ---------------- bench probe target/reference hooks ---------------- */

typedef struct {
    bool valid;
    uint16_t *target;
    size_t stride;
    int tw, th;
    bool active;
    bool rest_pass;
    bool suppress;
    bool bake;
    bool prim_back;
    render_fast_stats_t stats;
} rf_probe_saved_t;

static rf_probe_saved_t s_rf_probe_saved;

bool render_fast_probe_begin(render_ctx_t *ctx, uint16_t *target, int width, int height,
                             size_t stride)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !target || width <= 0 || height <= 0 || stride < (size_t)width) {
        return false;
    }
    if (s_rf_probe_saved.valid) return false;
    s_rf_probe_saved.valid = true;
    s_rf_probe_saved.target = fast->target;
    s_rf_probe_saved.stride = fast->stride;
    s_rf_probe_saved.tw = fast->tw;
    s_rf_probe_saved.th = fast->th;
    s_rf_probe_saved.active = fast->active;
    s_rf_probe_saved.rest_pass = fast->rest_pass;
    s_rf_probe_saved.suppress = fast->suppress;
    s_rf_probe_saved.bake = fast->bake;
    s_rf_probe_saved.prim_back = fast->prim_back;
    s_rf_probe_saved.stats = fast->stats;
    fast->target = target;
    fast->stride = stride;
    fast->tw = width;
    fast->th = height;
    fast->active = true;
    fast->rest_pass = false;
    fast->suppress = false;
    fast->bake = false;
    fast->prim_back = false;
    memset(&fast->stats, 0, sizeof(fast->stats));
    return true;
}

void render_fast_probe_end(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !s_rf_probe_saved.valid) return;
    fast->target = s_rf_probe_saved.target;
    fast->stride = s_rf_probe_saved.stride;
    fast->tw = s_rf_probe_saved.tw;
    fast->th = s_rf_probe_saved.th;
    fast->active = s_rf_probe_saved.active;
    fast->rest_pass = s_rf_probe_saved.rest_pass;
    fast->suppress = s_rf_probe_saved.suppress;
    fast->bake = s_rf_probe_saved.bake;
    fast->prim_back = s_rf_probe_saved.prim_back;
    fast->stats = s_rf_probe_saved.stats;
    memset(&s_rf_probe_saved, 0, sizeof(s_rf_probe_saved));
}

bool render_fast_probe_expected(render_ctx_t *ctx, Texture2D tex, Rectangle src,
                                Rectangle dest, Vector2 origin, float rotation,
                                uint8_t tint_a, uint16_t bg, int x, int y,
                                uint16_t *expected, uint8_t *raw_a, uint16_t *src_px)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (expected) *expected = bg;
    if (raw_a) *raw_a = 0;
    if (src_px) *src_px = 0;
    if (!fast || !expected) return false;
    if (!tint_a || !src.width || !src.height || !dest.width || !dest.height) return true;
    const int source_x = (int)src.x;
    const int source_y = (int)src.y;
    const rf_frame_t *fr = rf_lookup(fast, tex.id, source_x, source_y);
    if (!fr || (int)src.width != (int)fr->w || (int)src.height != (int)fr->h) {
        return false;
    }
    const rf_atlas_t *atlas = &fast->atlases[fr->atlas];
    if (!atlas->valid) return false;
    const float sw = src.width, sh = src.height;
    const float adw = fabsf(dest.width), adh = fabsf(dest.height);
    const float rad = (fabsf(rotation) >= 360.0f ? fmodf(rotation, 360.0f) : rotation) *
                      0.01745329252f;
    int sx = -1, sy = -1;
    if (fabsf(rotation) < 0.001f) {
        const int left = (int)(dest.x - origin.x);
        const int top = (int)(dest.y - origin.y);
        const int dw = (int)adw, dh = (int)adh;
        if (x < left || y < top || x >= left + dw || y >= top + dh) return true;
        rf_sample_step_t xstep = rf_sample_step(x - left, (int)sw, dw);
        rf_sample_step_t ystep = rf_sample_step(y - top, (int)sh, dh);
        sx = rf_sample_next(&xstep) + source_x;
        sy = rf_sample_next(&ystep) + source_y;
    } else {
        const float cs = cosf(rad), sn = sinf(rad);
        const float dx = (float)x + 0.5f - dest.x;
        const float dy = (float)y + 0.5f - dest.y;
        const float lx = dx * cs + dy * sn + origin.x;
        const float ly = -dx * sn + dy * cs + origin.y;
        if (lx < 0.0f || ly < 0.0f || lx >= adw || ly >= adh) return true;
        sx = (int)((lx * sw) / adw) + source_x;
        sy = (int)((ly * sh) / adh) + source_y;
    }
    if ((unsigned)sx >= (unsigned)atlas->width || (unsigned)sy >= (unsigned)atlas->height) {
        return true;
    }
    const size_t idx = (size_t)sy * (size_t)atlas->width + (size_t)sx;
    unsigned ra = fr->opaque ? 255U
                             : (atlas->alpha ? atlas->alpha[idx] : 255U);
    if (raw_a) *raw_a = (uint8_t)ra;
    uint16_t sp = atlas->rgb[idx];
    if (src_px) *src_px = sp;
    if (!ra) return true;
    if (ra == 255U && tint_a == 255U) {
        *expected = sp;
    } else {
        *expected = rf_texture_blend(bg, sp, ra, 255U, 255U, 255U, tint_a, true);
    }
    return true;
}

/* ---------------- init ---------------- */

static bool rf_atlas_open(struct render_fast *fast, int index, const char *name, int32_t tex_id)
{
    rf_atlas_t *a = &fast->atlases[index];
    memset(a, 0, sizeof(*a));
    if (raylib_lite_asset_open(name, &a->view) != RAYLIB_LITE_OK) return false;
    if (a->view.size < sizeof(rf_header_t)) goto fail;
    rf_header_t h;
    memcpy(&h, a->view.data, sizeof(h));
    if (h.magic != 0x3141534dU || !h.width || !h.height ||
        h.width > RF_MAX_ATLAS_DIM || h.height > RF_MAX_ATLAS_DIM) {
        goto fail;
    }
    size_t frame_bytes = (size_t)h.frame_count * sizeof(rf_raw_frame_t);
    size_t rgb_off = sizeof(rf_header_t) + frame_bytes;
    uint64_t need = (uint64_t)rgb_off + h.rgb_bytes + h.alpha_bytes;
    if (need > a->view.size || h.rgb_bytes != (uint64_t)h.width * h.height * 2U ||
        h.frame_count > RF_FRAME_MAX) {
        goto fail;
    }
    a->rgb = (const uint16_t *)(a->view.data + rgb_off);
    a->alpha = h.alpha_bytes ? a->view.data + rgb_off + h.rgb_bytes : NULL;
    a->width = h.width;
    a->height = h.height;
    a->frame_count = h.frame_count;
    a->tex_id = tex_id;
    a->valid = true;
    return true;
fail:
    raylib_lite_asset_release(&a->view);
    memset(a, 0, sizeof(*a));
    return false;
}

static bool rf_register_atlas(struct render_fast *fast, int index, const rf_raw_frame_t *raw,
                              int count)
{
    (void)raw;
    const rf_atlas_t *a = &fast->atlases[index];
    int32_t tex_id = a->tex_id;
    if (!a->valid || tex_id <= 0) return false;
    const rf_raw_frame_t *frames =
        (const rf_raw_frame_t *)(a->view.data + sizeof(rf_header_t));
    for (int i = 0; i < count; ++i) {
        if (fast->frame_count >= RF_FRAME_MAX) return false;
        const rf_raw_frame_t *r = &frames[i];
        if (!r->width || !r->height || r->x + r->width > a->width ||
            r->y + r->height > a->height) {
            continue;
        }
        int idx = fast->frame_count++;
        rf_frame_t *f = &fast->frames[idx];
        f->x = r->x;
        f->y = r->y;
        f->w = r->width;
        f->h = r->height;
        f->atlas = (uint8_t)index;
        f->opaque = 0;
        if (!rf_hash_insert(fast, rf_key((uint32_t)tex_id, r->x, r->y), idx)) return false;
    }
    return true;
}

static void rf_mark_opaque(struct render_fast *fast, const Rectangle *src)
{
    const rf_frame_t *fr = NULL;
    for (int i = 0; i < fast->frame_count; ++i) {
        if ((int)fast->frames[i].x == (int)src->x && (int)fast->frames[i].y == (int)src->y &&
            (int)fast->frames[i].w == (int)src->width &&
            (int)fast->frames[i].h == (int)src->height) {
            fr = &fast->frames[i];
            break;
        }
    }
    if (!fr) return;
    const rf_atlas_t *a = &fast->atlases[fr->atlas];
    if (!a->alpha) {
        fast->frames[fr - fast->frames].opaque = 1;
        return;
    }
    for (int y = 0; y < fr->h; ++y) {
        const uint8_t *row = a->alpha + (size_t)(fr->y + y) * (size_t)a->width + fr->x;
        for (int x = 0; x < fr->w; ++x) {
            if (row[x] != 255) return;
        }
    }
    fast->frames[fr - fast->frames].opaque = 1;
}

static void rf_rest_steady_free(struct render_fast *fast);

static void rf_rest_free(struct render_fast *fast)
{
    if (fast->rest_base_cur) rf_psram_free(fast->rest_base_cur);
    if (fast->rest_mid_cur) rf_psram_free(fast->rest_mid_cur);
    if (fast->rest_mid41_cur) rf_psram_free(fast->rest_mid41_cur);
    if (fast->rest_final_cur) rf_psram_free(fast->rest_final_cur);
    fast->rest_base_cur = NULL;
    fast->rest_mid_cur = NULL;
    fast->rest_mid41_cur = NULL;
    fast->rest_final_cur = NULL;
    rf_state_map_free(&fast->glint_map);
    rf_state_map_free(&fast->vig_map);
    rf_state_map_free(&fast->soft_map);
    rf_state_map_free(&fast->scrim_map);
    rf_state_map_free(&fast->ambient_map);
    for (int i = 0; i < RF_REST_LEVEL_COUNT; ++i) {
        if (fast->rest_base_deltas[i]) rf_psram_free(fast->rest_base_deltas[i]);
        if (fast->rest_mid_deltas[i]) rf_psram_free(fast->rest_mid_deltas[i]);
        if (fast->rest_mid41_deltas[i]) rf_psram_free(fast->rest_mid41_deltas[i]);
        if (fast->rest_final_deltas[i]) rf_psram_free(fast->rest_final_deltas[i]);
        fast->rest_base_deltas[i] = NULL;
        fast->rest_mid_deltas[i] = NULL;
        fast->rest_mid41_deltas[i] = NULL;
        fast->rest_final_deltas[i] = NULL;
        fast->rest_base_delta_count[i] = 0;
        fast->rest_mid_delta_count[i] = 0;
        fast->rest_mid41_delta_count[i] = 0;
        fast->rest_final_delta_count[i] = 0;
    }
    rf_rest_steady_free(fast);
    if (fast->sway_mid_cur) rf_psram_free(fast->sway_mid_cur);
    if (fast->sway_mid41_cur) rf_psram_free(fast->sway_mid41_cur);
    if (fast->sway_final_cur) rf_psram_free(fast->sway_final_cur);
    fast->sway_mid_cur = NULL;
    fast->sway_mid41_cur = NULL;
    fast->sway_final_cur = NULL;
    for (int i = 0; i < RF_REST_LEVEL_COUNT; ++i) {
        if (fast->sway_mid_deltas[i]) rf_psram_free(fast->sway_mid_deltas[i]);
        if (fast->sway_mid41_deltas[i]) rf_psram_free(fast->sway_mid41_deltas[i]);
        if (fast->sway_final_deltas[i]) rf_psram_free(fast->sway_final_deltas[i]);
        fast->sway_mid_deltas[i] = NULL;
        fast->sway_mid41_deltas[i] = NULL;
        fast->sway_final_deltas[i] = NULL;
        fast->sway_mid_delta_count[i] = 0;
        fast->sway_mid41_delta_count[i] = 0;
        fast->sway_final_delta_count[i] = 0;
    }
    fast->sway_level = 0;
    fast->sway_ready = false;
    if (fast->post_contiguous) {
        if (fast->post_mid26) rf_psram_free(fast->post_mid26);
    } else {
        if (fast->post_mid26) rf_psram_free(fast->post_mid26);
        if (fast->post_final26) rf_psram_free(fast->post_final26);
        if (fast->post_mid31) rf_psram_free(fast->post_mid31);
        if (fast->post_mid41) rf_psram_free(fast->post_mid41);
    }
    fast->post_mid26 = NULL;
    fast->post_final26 = NULL;
    fast->post_mid31 = NULL;
    fast->post_mid41 = NULL;
    fast->post_ready = false;
    fast->post_contiguous = false;
    fast->plate_mode = RF_PLATE_NONE;
    fast->plate_mid_cur = NULL;
    fast->rest_back_count = 0;
    fast->rest_back_idx_bake = NULL;
    for (int i = 0; i < RF_REST_EARLY_TICKS; ++i) {
        if (fast->rest_ticks[i].runs) rf_psram_free(fast->rest_ticks[i].runs);
        if (fast->rest_ticks[i].mid) rf_psram_free(fast->rest_ticks[i].mid);
        if (fast->rest_ticks[i].final_diff) {
            rf_psram_free(fast->rest_ticks[i].final_diff);
        }
        if (fast->rest_ticks[i].final_bits) {
            rf_psram_free(fast->rest_ticks[i].final_bits);
        }
        fast->rest_ticks[i].runs = NULL;
        fast->rest_ticks[i].mid = NULL;
        fast->rest_ticks[i].final_diff = NULL;
        fast->rest_ticks[i].final_bits = NULL;
        fast->rest_ticks[i].final_diff_count = 0;
        fast->rest_ticks[i].run_count = 0;
        fast->rest_ticks[i].count = 0;
        fast->rest_ticks[i].used = false;
        fast->rest_ticks[i].valid = false;
        fast->rest_ticks[i].level = 0;
    }
    fast->rest_tick_count = 0;
    fast->rest_tick_active = NULL;
    for (int i = 0; i < RF_SHEEN_TABLE_COUNT; ++i) {
        rf_sheen_table_free(&fast->sheen_tables[i]);
    }
    fast->rest_level = 0;
    fast->rest_ready = false;
    fast->rest_pass = false;
    fast->rest_sheen_pending_count = 0;
}

void render_fast_get_diag(const render_ctx_t *ctx, render_fast_diag_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    const struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return;
    out->rest_ready = fast->rest_ready;
    out->sway_ready = fast->sway_ready;
    out->post_ready = fast->post_ready;
    out->steady_ready = fast->rest_steady_ready;
#if defined(ESP_PLATFORM)
    out->sway_helper = rf_sway_helper_status();
#else
    out->sway_helper = false;
#endif
    out->rest_ms = fast->init_rest_ms;
    out->sway_ms = fast->init_sway_ms;
    out->post_ms = fast->init_post_ms;
    out->show_ms = fast->init_show_ms;
    out->sheen_ms = fast->init_sheen_ms;
    out->total_ms = fast->init_total_ms;
    out->glint_states = fast->glint_map.state_count;
    out->vig_states = fast->vig_map.state_count;
    out->soft_states = fast->soft_map.state_count;
    out->scrim_states = fast->scrim_map.state_count;
    for (int i = 0; i < 4; ++i) {
        out->bake_free_before[i] = fast->bake_free_before[i];
        out->bake_largest_before[i] = fast->bake_largest_before[i];
        out->bake_free_after[i] = fast->bake_free_after[i];
        out->bake_largest_after[i] = fast->bake_largest_after[i];
    }
    out->post_alloc_mode = fast->post_alloc_mode;
    out->post_fail_stage = fast->post_fail_stage;
}

void render_fast_shutdown(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return;
    for (int i = 0; i < RF_ATLAS_COUNT; ++i) {
        if (fast->atlases[i].valid) raylib_lite_asset_release(&fast->atlases[i].view);
    }
    if (fast->show_plate) rf_psram_free(fast->show_plate);
    rf_rest_free(fast);
    for (int i = 0; i < RF_PETAL_TABLE_COUNT; ++i) {
        rf_petal_table_free(&fast->petal_tables[i]);
    }
#if defined(ESP_PLATFORM)
    if (fast->ppa_srm) {
        (void)ppa_unregister_client(fast->ppa_srm);
        fast->ppa_srm = NULL;
    }
    rf_sway_helper_shutdown();
#endif
    free(fast);
    ctx->fast = NULL;
}

static void rf_fill_flat(struct render_fast *fast, uint16_t pixel)
{
    if (fast->stride == (size_t)fast->tw) {
        raylib_lite_rgb565_fill(fast->target, pixel, (size_t)fast->tw * (size_t)fast->th);
    } else {
        for (int y = 0; y < fast->th; ++y) {
            raylib_lite_rgb565_fill(fast->target + (size_t)y * fast->stride, pixel,
                                    (size_t)fast->tw);
        }
    }
}

/* Bake the show/charge background plate: bgd + table_light(alpha=235). It is
 * bit-identical to clear(bgd) followed by table_light at tl_light==1 and is
 * used only while the Engine layer order has nothing between the two. */
static void rf_bake_show_plate(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx->fast;
    const app_flower_info_t *info = app_game_flower_default();
    if (!info) return;
    uint16_t *plate = rf_psram_aligned_alloc((size_t)RF_PLATE_PIXELS * sizeof(uint16_t));
    if (!plate) return;
    fast->show_plate = plate;
    uint16_t *saved_target = fast->target;
    size_t saved_stride = fast->stride;
    int saved_w = fast->tw, saved_h = fast->th;
    bool saved_active = fast->active, saved_bake = fast->bake;
    fast->target = plate;
    fast->stride = APP_RENDER_W;
    fast->tw = APP_RENDER_W;
    fast->th = APP_RENDER_H;
    fast->active = true;
    fast->bake = true;
    const app_flower_palette_t *pal = &info->palette;
    Color bgd = {pal->bgd[0], pal->bgd[1], pal->bgd[2], 255};
    rf_fill_flat(fast, rf_rgb565(bgd));
    Color tint = {255, 255, 255, rf_a8(0.92f)};
    render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_TABLE_LIGHT],
                     false, false, (Rectangle){0.0f, 0.0f, (float)APP_RENDER_W, (float)APP_RENDER_H},
                     (Vector2){0.0f, 0.0f}, 0.0f, tint);
    fast->target = saved_target;
    fast->stride = saved_stride;
    fast->tw = saved_w;
    fast->th = saved_h;
    fast->active = saved_active;
    fast->bake = saved_bake;
}

static bool rf_make_deltas(const uint16_t *next_plate, const uint16_t *prev_plate,
                           size_t *budget, rf_delta_t **out, uint32_t *out_count)
{
    *out = NULL;
    *out_count = 0;
    uint32_t n = 0;
    for (int i = 0; i < RF_PLATE_PIXELS; ++i) {
        if (next_plate[i] != prev_plate[i]) n++;
    }
    if (!n) return true;
    size_t bytes = (size_t)n * sizeof(rf_delta_t);
    if (bytes > *budget) return false;
    rf_delta_t *d = rf_psram_alloc(bytes);
    if (!d) return false;
    uint32_t k = 0;
    for (int i = 0; i < RF_PLATE_PIXELS; ++i) {
        if (next_plate[i] != prev_plate[i]) {
            d[k].idx = (uint32_t)i;
            d[k].prev = prev_plate[i];
            d[k].next = next_plate[i];
            ++k;
        }
    }
    *budget -= bytes;
    *out = d;
    *out_count = n;
    return true;
}

/* Precompose the fixed rest overlay sources into contiguous screen-space
 * tables: glints480 (480x480) and the 240x240 vignette with the exact
 * per-pixel lookup mapping. Entries pack expanded RGB + raw alpha; applying
 * them is one table read and the same integer white-blend as the Engine. */
static int rf_state_hist_cmp(const void *a, const void *b)
{
    const rf_state_hist_t *ha = (const rf_state_hist_t *)a;
    const rf_state_hist_t *hb = (const rf_state_hist_t *)b;
    if (ha->count != hb->count) return ha->count < hb->count ? 1 : -1;
    if (ha->key != hb->key) return ha->key < hb->key ? -1 : 1;
    return 0;
}

static inline uint32_t rf_state_hash(uint32_t key, uint32_t mask)
{
    return ((key * 0x9E3779B1u) ^ (key >> 15)) & mask;
}

static inline uint32_t rf_atlas_overlay_packed(const rf_atlas_t *atlas, int sx, int sy)
{
    if (!atlas || !atlas->valid) return 0;
    if ((unsigned)sx >= (unsigned)atlas->width || (unsigned)sy >= (unsigned)atlas->height) {
        return 0;
    }
    const size_t si = (size_t)sy * (size_t)atlas->width + (size_t)sx;
    const unsigned raw_a = atlas->alpha ? atlas->alpha[si] : 255U;
    if (!raw_a) return 0;
    return rf_pack_overlay(atlas->rgb[si], raw_a);
}

/* Compress one atlas frame's nonzero overlay states into a dense id map plus
 * per-state exact output tables. The top-frequency states get ids 1..N; the
 * rare tail (wide glint maps) is stored in one dense 4-byte aligned packed
 * array and blended with the direct-quotient arithmetic kernel. */
static void rf_map_fail_log(const char *name, const char *stage, int w, int h,
                            uint32_t max_states, bool wide)
{
#if defined(ESP_PLATFORM)
    ESP_LOGE("flower",
             "flower_fast map_build_fail map=%s stage=%s w=%d h=%d max_states=%lu "
             "wide=%d free_internal=%lu free_spiram=%lu largest_spiram=%lu "
             "largest_internal=%lu",
             name ? name : "?", stage, w, h, (unsigned long)max_states,
             wide ? 1 : 0,
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
#else
    (void)name; (void)stage; (void)w; (void)h; (void)max_states; (void)wide;
#endif
}

static bool rf_state_map_build(const char *name, rf_state_map_t *m,
                               const rf_atlas_t *atlas, int sx, int sy,
                               int w, int h, uint32_t max_states, bool wide,
                               bool table16, bool table_psram, bool flags_psram)
{
    memset(m, 0, sizeof(*m));
    if (!atlas || !atlas->valid || w <= 0 || h <= 0 || w > 512 || h > 512) {
        rf_map_fail_log(name, "args", w, h, max_states, wide);
        return false;
    }
    const uint32_t max_id = wide ? 0x7FFFu : RF_OVERLAY_MAX_STATES;
    if (max_states > max_id) max_states = max_id;
    const uint32_t pixels = (uint32_t)w * (uint32_t)h;
    const uint32_t cap = wide ? 32768u : 1024u;
    const uint32_t mask = cap - 1u;
    rf_state_hist_t *hist = rf_psram_alloc((size_t)cap * sizeof(*hist));
    if (!hist) {
        rf_map_fail_log(name, "hist_alloc", w, h, max_states, wide);
        return false;
    }
    memset(hist, 0, (size_t)cap * sizeof(*hist));
    uint32_t unique = 0;
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const uint32_t packed = rf_atlas_overlay_packed(atlas, sx + x, sy + y);
            if (!packed) continue;
            uint32_t slot = rf_state_hash(packed, mask);
            for (;;) {
                if (!hist[slot].key) {
                    if (unique + 1u > cap / 2u) {
                        rf_psram_free(hist);
                        rf_map_fail_log(name, "unique_overflow", w, h, max_states, wide);
                        return false;
                    }
                    hist[slot].key = packed;
                    hist[slot].count = 1u;
                    ++unique;
                    break;
                }
                if (hist[slot].key == packed) {
                    hist[slot].count++;
                    break;
                }
                slot = (slot + 1u) & mask;
            }
        }
    }
    if (!unique) {
        const size_t map_bytes =
            (size_t)pixels * (wide ? sizeof(uint16_t) : sizeof(uint8_t));
        void *map = rf_psram_alloc(map_bytes);
        rf_psram_free(hist);
        if (!map) {
            rf_map_fail_log(name, "map_alloc_empty", w, h, max_states, wide);
            return false;
        }
        memset(map, 0, map_bytes);
        m->valid = true;
        m->w = w;
        m->h = h;
        m->wide = wide;
        m->map = map;
        return true;
    }
    uint32_t n = 0;
    for (uint32_t i = 0; i < cap; ++i) {
        if (hist[i].key) {
            if (n != i) hist[n] = hist[i];
            ++n;
        }
    }
    qsort(hist, unique, sizeof(*hist), rf_state_hist_cmp);
    uint32_t nonzero_pixels = 0;
    for (uint32_t i = 0; i < unique; ++i) nonzero_pixels += hist[i].count;
    const uint32_t nstates = unique < max_states ? unique : max_states;
    const uint32_t table_limit = wide ? RF_GLINT_TABLE_STATES : RF_STATE_HOT_STATES;
    const uint32_t table_states = nstates < table_limit ? nstates : table_limit;
    const uint32_t rare_states = unique - nstates;
    bool rare_direct = wide && unique <= max_id;
    const uint32_t rare_all = rare_direct ? unique : 0u;
    uint32_t *rare_packed = NULL;
    bool rare_hot = false;
    if (rare_direct) {
        rare_packed = (uint32_t *)rf_hot_alloc((size_t)rare_all * sizeof(uint32_t));
        rare_hot = rare_packed != NULL;
        if (!rare_hot) {
            rare_packed = (uint32_t *)rf_psram_alloc(
                (size_t)rare_all * sizeof(uint32_t));
            rare_hot = false;
            if (!rare_packed) rare_direct = false;
        }
    }
    const uint32_t rare_count = rare_direct ? rare_states : 0u;
    if (rare_direct) {
        for (uint32_t i = 0; i < rare_all; ++i) {
            const uint32_t key = hist[i].key;
            /* low16 RGB565, bits16..23 expanded G8, bits24..31 raw alpha */
            rare_packed[i] = (key & 0xff000000u) |
                             ((key & 0x0000ff00u) << 8) |
                             (uint32_t)rf_rgb565_from_packed(key);
        }
    }
    const uint32_t hash_entries = rare_direct ? unique : nstates;
    uint32_t lcap = 16u;
    while (lcap < hash_entries * 2u) lcap <<= 1;
    const uint32_t lmask = lcap - 1u;
    uint16_t *lookup = (uint16_t *)rf_psram_alloc((size_t)lcap * sizeof(uint16_t));
    if (!lookup) {
        rf_state_rare_free(rare_packed, rare_hot);
        rf_psram_free(hist);
        rf_map_fail_log(name, "lookup_alloc", w, h, max_states, wide);
        return false;
    }
    memset(lookup, 0, (size_t)lcap * sizeof(uint16_t));
    for (uint32_t i = 0; i < hash_entries; ++i) {
        uint32_t slot = rf_state_hash(hist[i].key, lmask);
        while (lookup[slot]) slot = (slot + 1u) & lmask;
        lookup[slot] = (uint16_t)(i + 1u);
    }
    const size_t map_bytes = (size_t)pixels * (wide ? sizeof(uint16_t) : sizeof(uint8_t));
    const size_t table_entries = table_states + (wide ? 1u : 0u);
    const bool cold_flags = table_psram || flags_psram;
    /* The cold scrim map packs its byte table and flags into the map block:
     * keeping them as one PSRAM allocation avoids carving a separate block
     * out of the largest free PSRAM region (which otherwise drops below the
     * 460,800 B full-frame probe arena). */
    const bool pack_cold = table_psram && flags_psram && !table16 && !wide;
    const size_t cold_table_bytes = table_entries * RF_STATE_TABLE_BYTES;
    const size_t map_alloc_bytes = map_bytes +
        (pack_cold ? cold_table_bytes + (size_t)nstates + 1u : 0u);
    void *map = rf_psram_alloc(map_alloc_bytes);
    uint32_t *states = rf_psram_alloc((size_t)nstates * sizeof(uint32_t));
    uint8_t *table_base = NULL;
    uint8_t *table = NULL;
    uint8_t *table_id0 = NULL;
    uint16_t *table16_base = NULL;
    uint8_t *state_flags = NULL;
    if (pack_cold) {
        if (map) {
            table_base = (uint8_t *)map + map_bytes;
            table = table_base;
            state_flags = table_base + cold_table_bytes;
        }
    } else if (table16) {
        table16_base = table_psram
            ? rf_psram_alloc((size_t)table_states * RF_STATE_TABLE16_BYTES)
            : rf_hot_alloc((size_t)table_states * RF_STATE_TABLE16_BYTES);
    } else {
        table_base = table_psram
            ? rf_psram_alloc(table_entries * RF_STATE_TABLE_BYTES)
            : rf_hot_alloc(table_entries * RF_STATE_TABLE_BYTES);
        table = table_base;
        if (table_base && wide) {
            for (unsigned d = 0; d < 32U; ++d) {
                table_base[d] = (uint8_t)d;
                table_base[96U + d] = (uint8_t)d;
            }
            for (unsigned d = 0; d < 64U; ++d) table_base[32U + d] = (uint8_t)d;
            table_id0 = table_base;
            table = table_base + RF_STATE_TABLE_BYTES;
        }
    }
    bool flags_hot = false;
    if (!pack_cold) {
        state_flags = cold_flags
            ? rf_psram_alloc((size_t)nstates + 1u)
            : rf_hot_alloc((size_t)nstates + 1u);
        flags_hot = !cold_flags && state_flags != NULL;
        if (!state_flags && !cold_flags) {
            state_flags = rf_psram_alloc((size_t)nstates + 1u);
        }
    }
    uint32_t *state_pixels = rf_psram_alloc((size_t)nstates * sizeof(uint32_t));
    bool ok = map && states && (table16 ? table16_base != NULL : table != NULL) &&
              state_flags && state_pixels &&
              (!rare_direct || rare_packed != NULL);
    if (ok) {
        for (uint32_t i = 0; i < nstates; ++i) {
            states[i] = hist[i].key;
            state_pixels[i] = hist[i].count;
        }
        memset(state_flags, 0, (size_t)nstates + 1u);
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const uint32_t mi = (uint32_t)y * (uint32_t)w + (uint32_t)x;
                const uint32_t packed = rf_atlas_overlay_packed(atlas, sx + x, sy + y);
                uint32_t id = 0;
                if (packed) {
                    uint32_t slot = rf_state_hash(packed, lmask);
                    bool found = false;
                    while (lookup[slot]) {
                        const uint32_t idx = (uint32_t)lookup[slot] - 1u;
                        if (hist[idx].key == packed) {
                            id = idx + 1u;
                            found = true;
                            break;
                        }
                        slot = (slot + 1u) & lmask;
                    }
                    if (!found) id = wide ? RF_STATE_RARE16 : RF_STATE_RARE8;
                }
                if (wide) ((uint16_t *)map)[mi] = (uint16_t)id;
                else ((uint8_t *)map)[mi] = (uint8_t)id;
            }
        }
    }
    rf_psram_free(lookup);
    rf_psram_free(hist);
    if (!ok) {
        if (map) rf_psram_free(map);
        if (states) rf_psram_free(states);
        if (!pack_cold) {
            if (table_base) {
                if (table_psram) rf_psram_free(table_base);
                else rf_hot_free(table_base);
            }
            if (table16_base) {
                if (table_psram) rf_psram_free(table16_base);
                else rf_hot_free(table16_base);
            }
        }
        rf_state_rare_free(rare_packed, rare_hot);
        if (state_flags && !pack_cold) {
            if (flags_hot) rf_hot_free(state_flags);
            else rf_psram_free(state_flags);
        }
        if (state_pixels) rf_psram_free(state_pixels);
        rf_map_fail_log(name, "hot_or_map_alloc", w, h, max_states, wide);
        return false;
    }
    if (!rare_direct) {
        rf_state_rare_free(rare_packed, rare_hot);
        rare_packed = NULL;
        rare_hot = false;
    }
    m->valid = true;
    m->w = w;
    m->h = h;
    m->wide = wide;
    m->map = map;
    m->state_count = (uint16_t)nstates;
    m->table_states = (uint16_t)table_states;
    m->states = states;
    m->table = table;
    m->table16 = table16_base;
    m->table_id0 = table_id0;
    m->table_psram = table_psram;
    m->cold_in_map = pack_cold;
    m->table_ta = 0;
    m->table_valid = false;
    m->rare_count = rare_count;
    m->rare_total = rare_states;
    m->rare_packed_all = rare_packed;
    m->rare_all = rare_direct ? rare_all : 0u;
    m->rare_hot = rare_hot;
    m->rare_direct = rare_direct;
    m->state_flags = state_flags;
    m->flags_hot = flags_hot;
    m->state_pixels = state_pixels;
    m->nonzero_pixels = nonzero_pixels;
    m->src_rgb = atlas->rgb ? atlas->rgb + (size_t)sy * (size_t)atlas->width + (size_t)sx
                            : NULL;
    m->src_alpha = atlas->alpha
        ? atlas->alpha + (size_t)sy * (size_t)atlas->width + (size_t)sx
        : NULL;
    m->src_stride = atlas->width;
    return true;
}

static void rf_build_ambient_lut(render_ctx_t *ctx, struct render_fast *fast)
{
    (void)ctx;
    if (!fast || fast->ambient_w != 240 || fast->ambient_h != 240) return;
    const rf_atlas_t *fx = &fast->atlases[2];
    if (!rf_state_map_build("ambient", &fast->ambient_map, fx, fast->ambient_x,
                            fast->ambient_y, fast->ambient_w, fast->ambient_h,
                            RF_OVERLAY_MAX_STATES, false, false, false, false)) {
        /* Optional acceleration: fall back to the generic fullscreen blit. */
        rf_state_map_free(&fast->ambient_map);
    }
}

static bool rf_build_overlay_luts(render_ctx_t *ctx, struct render_fast *fast,
                                  bool include_ambient)
{
    const rf_atlas_t *hero = &fast->atlases[1];
    const rf_atlas_t *fx = &fast->atlases[2];
    rf_state_map_free(&fast->glint_map);
    rf_state_map_free(&fast->vig_map);
    rf_state_map_free(&fast->soft_map);
    rf_state_map_free(&fast->scrim_map);
    rf_state_map_free(&fast->ambient_map);
    fast->glint_x = (int)ctx->hero_src[APP_RENDER_HERO_GLINTS].x;
    fast->glint_y = (int)ctx->hero_src[APP_RENDER_HERO_GLINTS].y;
    fast->glint_w = (int)ctx->hero_src[APP_RENDER_HERO_GLINTS].width;
    fast->glint_h = (int)ctx->hero_src[APP_RENDER_HERO_GLINTS].height;
    fast->vig_x = (int)ctx->fx_src[APP_RENDER_FX_VIGNETTE].x;
    fast->vig_y = (int)ctx->fx_src[APP_RENDER_FX_VIGNETTE].y;
    fast->vig_w = (int)ctx->fx_src[APP_RENDER_FX_VIGNETTE].width;
    fast->vig_h = (int)ctx->fx_src[APP_RENDER_FX_VIGNETTE].height;
    fast->soft_x = (int)ctx->fx_src[APP_RENDER_FX_SOFT].x;
    fast->soft_y = (int)ctx->fx_src[APP_RENDER_FX_SOFT].y;
    fast->soft_w = (int)ctx->fx_src[APP_RENDER_FX_SOFT].width;
    fast->soft_h = (int)ctx->fx_src[APP_RENDER_FX_SOFT].height;
    fast->scrim_x = (int)ctx->fx_src[APP_RENDER_FX_SCRIM].x;
    fast->scrim_y = (int)ctx->fx_src[APP_RENDER_FX_SCRIM].y;
    fast->scrim_w = (int)ctx->fx_src[APP_RENDER_FX_SCRIM].width;
    fast->scrim_h = (int)ctx->fx_src[APP_RENDER_FX_SCRIM].height;
    fast->ambient_x = (int)ctx->fx_src[APP_RENDER_FX_AMBIENT].x;
    fast->ambient_y = (int)ctx->fx_src[APP_RENDER_FX_AMBIENT].y;
    fast->ambient_w = (int)ctx->fx_src[APP_RENDER_FX_AMBIENT].width;
    fast->ambient_h = (int)ctx->fx_src[APP_RENDER_FX_AMBIENT].height;
    for (int x = 0; x < APP_RENDER_W; ++x) {
        fast->vig_xmap[x] = (int16_t)(fast->vig_w == APP_RENDER_W
            ? x : (fast->vig_w > 0 ? (x * fast->vig_w) / APP_RENDER_W : 0));
    }
    for (int y = 0; y < APP_RENDER_H; ++y) {
        fast->vig_ymap[y] = (int16_t)(fast->vig_h == APP_RENDER_H
            ? y : (fast->vig_h > 0 ? (y * fast->vig_h) / APP_RENDER_H : 0));
    }
    if (fast->glint_w > 0 && fast->glint_h > 0) {
        if (!rf_state_map_build("glint", &fast->glint_map, hero, fast->glint_x,
                                fast->glint_y, fast->glint_w, fast->glint_h,
                                RF_GLINT_TABLE_STATES, true, false, false, true)) {
            return false;
        }
    }
    if (fast->vig_w > 0 && fast->vig_h > 0) {
        if (!rf_state_map_build("vig", &fast->vig_map, fx, fast->vig_x, fast->vig_y,
                                fast->vig_w, fast->vig_h, RF_OVERLAY_MAX_STATES, false,
                                true, false, false) ||
            fast->vig_map.rare_count) {
            rf_map_fail_log("vig", "rare_states", fast->vig_w, fast->vig_h,
                            RF_OVERLAY_MAX_STATES, false);
            rf_state_map_free(&fast->glint_map);
            rf_state_map_free(&fast->vig_map);
            return false;
        }
        rf_state_prepare(&fast->vig_map, 242U);
    }
    if (fast->soft_w == 240 && fast->soft_h == 240) {
        if (!rf_state_map_build("soft", &fast->soft_map, fx, fast->soft_x,
                                fast->soft_y, fast->soft_w, fast->soft_h,
                                RF_OVERLAY_MAX_STATES, false, true, false, false) ||
            fast->soft_map.rare_count) {
            rf_map_fail_log("soft", "rare_states", fast->soft_w, fast->soft_h,
                            RF_OVERLAY_MAX_STATES, false);
            rf_state_map_free(&fast->glint_map);
            rf_state_map_free(&fast->vig_map);
            rf_state_map_free(&fast->soft_map);
            return false;
        }
        rf_state_prepare(&fast->soft_map, 242U);
    }
    if (fast->scrim_w == 240 && fast->scrim_h == 240) {
        if (!rf_state_map_build("scrim", &fast->scrim_map, fx, fast->scrim_x,
                                fast->scrim_y, fast->scrim_w, fast->scrim_h,
                                RF_OVERLAY_MAX_STATES, false, false, true, true)) {
            rf_state_map_free(&fast->glint_map);
            rf_state_map_free(&fast->vig_map);
            rf_state_map_free(&fast->soft_map);
            rf_state_map_free(&fast->scrim_map);
            return false;
        }
    }
    /* Ambient (240x240 -> 480x480) is only drawn while baking rest/sway
     * plates; on device it is built in the late bake stage so its hot table
     * does not compete with the early internal-SRAM allocations. */
    if (include_ambient) {
        rf_build_ambient_lut(ctx, fast);
    }
    return true;
}

/* ---------------- steady-rest confetti program (built once) ---------------- */

typedef struct {
    rf_steady_span_t *spans;
    uint32_t span_count;
    rf_steady_point_t *points;
    uint32_t point_count;
    rf_steady_piece_t *back;
    uint32_t back_count;
    rf_steady_piece_t *front;
    uint32_t front_count;
    bool ok;
} rf_steady_build_t;

static inline void rf_steady_push_span(rf_steady_build_t *b, int y, int x0, int x1)
{
    if (!b->ok) return;
    if (y < 0 || y >= APP_RENDER_H) return;
    if (x0 < 0) x0 = 0;
    if (x1 > APP_RENDER_W) x1 = APP_RENDER_W;
    if (x0 >= x1) return;
    if (b->span_count >= RF_STEADY_SPAN_CAP) {
        b->ok = false;
        return;
    }
    rf_steady_span_t *s = &b->spans[b->span_count++];
    s->y = (int16_t)y;
    s->x0 = (int16_t)x0;
    s->x1 = (int16_t)x1;
}

static void rf_steady_record_triangle(rf_steady_build_t *b, int ax, int ay, int bx, int by,
                                      int cx, int cy)
{
    if (!b->ok) return;
    int minx = ax < bx ? (ax < cx ? ax : cx) : (bx < cx ? bx : cx);
    int maxx = ax > bx ? (ax > cx ? ax : cx) : (bx > cx ? bx : cx);
    int miny = ay < by ? (ay < cy ? ay : cy) : (by < cy ? by : cy);
    int maxy = ay > by ? (ay > cy ? ay : cy) : (by > cy ? by : cy);
    if (minx < 0) minx = 0;
    if (miny < 0) miny = 0;
    if (maxx >= APP_RENDER_W) maxx = APP_RENDER_W - 1;
    if (maxy >= APP_RENDER_H) maxy = APP_RENDER_H - 1;
    int64_t area = rf_edge(ax, ay, bx, by, cx, cy);
    if (!area || minx > maxx || miny > maxy) return;
    int winding = area > 0 ? 1 : -1;
    int vx[3] = {ax, bx, cx}, vy[3] = {ay, by, cy};
    int64_t slope[3], value[3], step[3];
    for (int i = 0; i < 3; ++i) {
        int j = (i + 1) % 3;
        slope[i] = ((int64_t)vy[j] - vy[i]) * winding;
        step[i] = -((int64_t)vx[j] - vx[i]) * winding;
        value[i] = rf_edge(vx[i], vy[i], vx[j], vy[j], 0, miny) * winding;
        if (!(slope[i] > 0 || (slope[i] == 0 && step[i] > 0))) value[i] -= 1;
    }
    for (int y = miny; y <= maxy; ++y) {
        int64_t first = minx, last = maxx;
        bool inside = true;
        for (int i = 0; i < 3; ++i) {
            if (slope[i] > 0) {
                int64_t lo = rf_tri_ceil_div(-value[i], slope[i]);
                if (lo > first) first = lo;
            } else if (slope[i] < 0) {
                int64_t hi = rf_tri_floor_div(value[i], -slope[i]);
                if (hi < last) last = hi;
            } else if (value[i] < 0) {
                inside = false;
            }
            value[i] += step[i];
        }
        if (inside && first <= last) rf_steady_push_span(b, y, (int)first, (int)last + 1);
    }
}

static void rf_steady_record_quad(rf_steady_build_t *b, float x, float y, float w, float h,
                                  float ang, float sq)
{
    float ca = cosf(ang), sa = sinf(ang);
    float hw = w * 0.5f;
    float hh = h * 0.5f * sq;
    if (hh < 0.55f) hh = 0.55f;
    float x0 = x + (-hw) * ca - (-hh) * sa, y0 = y + (-hw) * sa + (-hh) * ca;
    float x1 = x + hw * ca - (-hh) * sa, y1 = y + hw * sa + (-hh) * ca;
    float x2 = x + hw * ca - hh * sa, y2 = y + hw * sa + hh * ca;
    float x3 = x + (-hw) * ca - hh * sa, y3 = y + (-hw) * sa + hh * ca;
    int ix0 = (int)lroundf(x0), iy0 = (int)lroundf(y0);
    int ix1 = (int)lroundf(x1), iy1 = (int)lroundf(y1);
    int ix2 = (int)lroundf(x2), iy2 = (int)lroundf(y2);
    int ix3 = (int)lroundf(x3), iy3 = (int)lroundf(y3);
    rf_steady_record_triangle(b, ix0, iy0, ix1, iy1, ix2, iy2);
    rf_steady_record_triangle(b, ix0, iy0, ix2, iy2, ix3, iy3);
}

static void rf_steady_record_ellipse(rf_steady_build_t *b, int cx, int cy, float rad)
{
    float rh = fabsf(rad), rv = fabsf(rad);
    if (rh < 0.5f || rv < 0.5f) return;
    int hy = (int)ceilf(rv);
    for (int y = -hy; y <= hy; ++y) {
        float ny = (y + 0.5f) / rv, remain = 1.0f - ny * ny;
        if (remain < 0.0f) continue;
        int span = (int)floorf(rh * sqrtf(remain));
        rf_steady_push_span(b, cy + y, cx - span, cx + span + 1);
    }
}

static void rf_steady_record_line(rf_steady_build_t *b, int x0, int y0, int x1, int y1)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1, dy = -abs(y1 - y0),
        sy = y0 < y1 ? 1 : -1;
    int error = dx + dy;
    for (;;) {
        if (b->ok && (unsigned)x0 < (unsigned)APP_RENDER_W &&
            (unsigned)y0 < (unsigned)APP_RENDER_H) {
            if (b->point_count >= RF_STEADY_POINT_CAP) {
                b->ok = false;
                return;
            }
            rf_steady_point_t *p = &b->points[b->point_count++];
            p->x = (int16_t)x0;
            p->y = (int16_t)y0;
        }
        if (!b->ok) return;
        if (x0 == x1 && y0 == y1) break;
        int twice = 2 * error;
        if (twice >= dy) {
            error += dy;
            x0 += sx;
        }
        if (twice <= dx) {
            error += dx;
            y0 += sy;
        }
    }
}

static bool rf_steady_piece_less(const rf_steady_piece_t *a, const rf_steady_piece_t *b)
{
    if (a->sort_key < b->sort_key) return true;
    if (a->sort_key > b->sort_key) return false;
    return a->orig < b->orig;
}

static void rf_steady_sort_pieces(rf_steady_piece_t *arr, uint32_t n)
{
    for (uint32_t i = 1; i < n; ++i) {
        rf_steady_piece_t tmp = arr[i];
        uint32_t j = i;
        while (j > 0 && rf_steady_piece_less(&tmp, &arr[j - 1])) {
            arr[j] = arr[j - 1];
            --j;
        }
        arr[j] = tmp;
    }
}

static void rf_steady_build_free(rf_steady_build_t *b)
{
    if (b->spans) rf_psram_free(b->spans);
    if (b->points) rf_psram_free(b->points);
    if (b->back) rf_psram_free(b->back);
    if (b->front) rf_psram_free(b->front);
    memset(b, 0, sizeof(*b));
}

static void rf_rest_steady_free(struct render_fast *fast)
{
    if (fast->rest_steady_back) rf_psram_free(fast->rest_steady_back);
    if (fast->rest_steady_front) rf_psram_free(fast->rest_steady_front);
    if (fast->rest_steady_spans) rf_psram_free(fast->rest_steady_spans);
    rf_prim_hot_free(fast, RF_PRIM_HOT_POINTS, fast->rest_steady_points);
    rf_prim_hot_free(fast, RF_PRIM_HOT_SLOTS, fast->rest_steady_slots);
    rf_prim_hot_free(fast, RF_PRIM_HOT_PIXELS, fast->rest_prim_pixels);
    rf_prim_hot_free(fast, RF_PRIM_HOT_BUF, fast->rest_prim_buf);
    rf_prim_hot_free(fast, RF_PRIM_HOT_STATE, fast->rest_prim_state);
    rf_prim_hot_free(fast, RF_PRIM_HOT_CLASS, fast->rest_prim_class);
    if (fast->rest_prim_pre_slot) rf_psram_free(fast->rest_prim_pre_slot);
    if (fast->rest_prim_base) rf_psram_free(fast->rest_prim_base);
    rf_prim_hot_free(fast, RF_PRIM_HOT_LEVEL_BASE, fast->rest_prim_level_base);
    rf_prim_hot_free(fast, RF_PRIM_HOT_GLINT_ID, fast->rest_prim_glint_id);
    if (fast->rest_prim_glint_packed) rf_psram_free(fast->rest_prim_glint_packed);
    rf_prim_hot_free(fast, RF_PRIM_HOT_VIG_ID, fast->rest_prim_vig_id);
    if (fast->rest_partial_slots) rf_psram_free(fast->rest_partial_slots);
    if (fast->rest_partial_off) rf_psram_free(fast->rest_partial_off);
    if (fast->rest_partial_cnt) rf_psram_free(fast->rest_partial_cnt);
    if (fast->rest_pre_petal) rf_psram_free(fast->rest_pre_petal);
    if (fast->rest_partial_plate) rf_psram_free(fast->rest_partial_plate);
    if (fast->rest_petal_layers) rf_psram_free(fast->rest_petal_layers);
    fast->rest_steady_back = NULL;
    fast->rest_steady_front = NULL;
    fast->rest_steady_spans = NULL;
    fast->rest_steady_points = NULL;
    fast->rest_steady_slots = NULL;
    fast->rest_prim_pixels = NULL;
    fast->rest_prim_buf = NULL;
    fast->rest_prim_state = NULL;
    fast->rest_prim_class = NULL;
    fast->rest_prim_pre_slot = NULL;
    fast->rest_prim_base = NULL;
    fast->rest_prim_level_base = NULL;
    fast->rest_prim_glint_id = NULL;
    fast->rest_prim_glint_packed = NULL;
    fast->rest_prim_vig_id = NULL;
    fast->rest_prim_hot_mask = 0;
    fast->rest_partial_slots = NULL;
    fast->rest_partial_off = NULL;
    fast->rest_partial_cnt = NULL;
    fast->rest_pre_petal = NULL;
    fast->rest_partial_plate = NULL;
    fast->rest_petal_layers = NULL;
    fast->rest_steady_back_count = 0;
    fast->rest_steady_front_count = 0;
    fast->rest_steady_span_count = 0;
    fast->rest_steady_point_count = 0;
    fast->rest_steady_slot_count = 0;
    fast->rest_prim_pixel_count = 0;
    fast->rest_partial_slot_count = 0;
    fast->rest_petal_layer_count = 0;
    fast->rest_steady_ready = false;
}

static uint32_t rf_steady_slot_find(const uint32_t *pix, uint32_t n, uint32_t idx)
{
    uint32_t lo = 0, hi = n;
    while (lo < hi) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        if (pix[mid] < idx) lo = mid + 1u;
        else hi = mid;
    }
    return (lo < n && pix[lo] == idx) ? lo : 0xFFFFFFFFu;
}

static bool rf_build_steady_confetti(struct render_fast *fast, app_game_handle_t game,
                                     const app_game_snapshot_t *settled_snap,
                                     const uint16_t *prim_map, uint32_t nback,
                                     const uint16_t *pre_petal_all,
                                     rf_petal_layer_t *petal_layers, uint32_t total_layers,
                                     const uint32_t *old_partial_off,
                                     const uint16_t *old_partial_cnt)
{
    rf_steady_build_t b;
    memset(&b, 0, sizeof(b));
    b.ok = true;
    b.spans = rf_psram_alloc((size_t)RF_STEADY_SPAN_CAP * sizeof(*b.spans));
    b.points = rf_psram_alloc((size_t)RF_STEADY_POINT_CAP * sizeof(*b.points));
    b.back = rf_psram_alloc((size_t)RF_STEADY_PIECE_CAP * sizeof(*b.back));
    b.front = rf_psram_alloc((size_t)RF_STEADY_PIECE_CAP * sizeof(*b.front));
    if (!b.spans || !b.points || !b.back || !b.front) {
        rf_steady_build_free(&b);
        return false;
    }
    const float t_settle = settled_snap->design_t;
    const uint32_t total = app_game_confetti_count(game);
    for (uint32_t i = 0; i < total && b.ok; ++i) {
        app_particle_draw_t st;
        if (!app_game_eval_confetti_at(game, i, t_settle, &st)) continue;
        if (st.mode != APP_PARTICLE_MODE_REST) {
            b.ok = false;
            break;
        }
        if (!(st.alpha > 0.012f)) {
            b.ok = false;
            break;
        }
        rf_steady_piece_t piece;
        memset(&piece, 0, sizeof(piece));
        if (!app_game_confetti_rest_params(game, i, &piece.base_alpha, &piece.twinkle,
                                           &piece.flip_ph, &piece.t0, &piece.t_land)) {
            b.ok = false;
            break;
        }
        const bool front = (st.flags & APP_PARTICLE_FLAG_FRONT) != 0;
        rf_steady_piece_t *arr = front ? b.front : b.back;
        uint32_t *arr_count = front ? &b.front_count : &b.back_count;
        if (*arr_count >= RF_STEADY_PIECE_CAP) {
            b.ok = false;
            break;
        }
        piece.orig = (uint16_t)i;
        piece.kind = st.ckind;
        piece.r = st.col[0];
        piece.g = st.col[1];
        piece.b = st.col[2];
        piece.sort_key = st.Y * 2.0f + (front ? 0.9f : 0.0f);
        piece.span_off = b.span_count;
        piece.point_off = b.point_count;
        if (st.ckind == 1) {
            piece.draws_base = 1;
            float rad = st.w * 0.5f * (0.55f + 0.45f * (st.sq > 0.35f ? st.sq : 0.35f));
            rf_steady_record_ellipse(&b, (int)lroundf(st.x), (int)lroundf(st.y), rad);
        } else {
            piece.draws_base = 2;
            rf_steady_record_quad(&b, st.x, st.y, st.w, st.h, st.rot, st.sq);
            if ((st.flags & APP_PARTICLE_FLAG_CROSS) != 0 && st.sq > 0.6f) {
                float hl = st.w * 0.72f;
                int ix = (int)lroundf(st.x), iy = (int)lroundf(st.y);
                int ihl = (int)lroundf(hl);
                rf_steady_record_line(&b, ix - ihl, iy, ix + ihl, iy);
                rf_steady_record_line(&b, ix, iy - ihl, ix, iy + ihl);
                piece.has_cross = 1;
            }
        }
        uint32_t sc = b.span_count - piece.span_off;
        uint32_t pc = b.point_count - piece.point_off;
        if (sc > 65535u || pc > 65535u) {
            b.ok = false;
            break;
        }
        piece.span_count = (uint16_t)sc;
        piece.point_count = (uint16_t)pc;
        arr[(*arr_count)++] = piece;
    }
    if (b.ok) {
        if (b.back_count == 0 && b.front_count == 0) b.ok = false;
    }
    if (!b.ok) {
        rf_steady_build_free(&b);
        return false;
    }
    rf_steady_sort_pieces(b.back, b.back_count);
    rf_steady_sort_pieces(b.front, b.front_count);

    const uint32_t span_count = b.span_count;
    const uint32_t point_count = b.point_count;
    uint8_t *mask = rf_psram_alloc((size_t)RF_PLATE_PIXELS);
    bool ok = mask != NULL;
    uint32_t P = 0;
    if (ok) {
        memset(mask, 0, (size_t)RF_PLATE_PIXELS);
        for (uint32_t si = 0; si < span_count; ++si) {
            const rf_steady_span_t *sp = &b.spans[si];
            const int base = (int)sp->y * APP_RENDER_W;
            for (int x = sp->x0; x < sp->x1; ++x) mask[base + x] = 1;
        }
        for (uint32_t qi = 0; qi < point_count; ++qi) {
            const rf_steady_point_t *pt = &b.points[qi];
            mask[(int)pt->y * APP_RENDER_W + pt->x] = 1;
        }
        for (int i = 0; i < RF_PLATE_PIXELS; ++i) {
            if (!mask[i]) continue;
            if (P >= 65535u) {
                ok = false;
                break;
            }
            P++;
        }
    }
    uint32_t *pixels = NULL;
    uint16_t *prim_buf = NULL;
    uint8_t *prim_state = NULL;
    uint8_t *prim_class = NULL;
    uint16_t *pre_slot = NULL;
    rf_steady_slot_span_t *conv_spans = NULL;
    uint16_t *conv_points = NULL;
    uint16_t *flat_slots = NULL;
    uint32_t flat_slot_count = 0;
    uint16_t *partial_slots = NULL;
    uint16_t *compact_pre = NULL;
    uint32_t *compact_off = NULL;
    uint16_t *compact_cnt = NULL;
    if (ok && P > 0) {
        pixels = rf_prim_cold_alloc(fast, RF_PRIM_HOT_PIXELS,
                                    (size_t)P * sizeof(uint32_t));
        if (pixels) {
            uint32_t s = 0;
            for (int i = 0; i < RF_PLATE_PIXELS; ++i) {
                if (mask[i]) pixels[s++] = (uint32_t)i;
            }
        } else {
            ok = false;
        }
    }
    /* Free the dense touch mask before the remaining steady allocations so
     * the post-sway/sway-ready/rest bake window stays well inside PSRAM. */
    if (mask) {
        rf_psram_free(mask);
        mask = NULL;
    }
    if (ok && P > 0) {
        prim_buf = rf_prim_cold_alloc(fast, RF_PRIM_HOT_BUF,
                                      (size_t)P * sizeof(uint16_t));
        prim_state = rf_prim_cold_alloc(fast, RF_PRIM_HOT_STATE, (size_t)P);
        prim_class = rf_prim_cold_alloc(fast, RF_PRIM_HOT_CLASS, (size_t)P);
        pre_slot = rf_psram_alloc((size_t)P * sizeof(uint16_t));
        if (!prim_buf || !prim_state || !prim_class || !pre_slot) ok = false;
    }
    if (ok && span_count) {
        conv_spans = rf_psram_alloc((size_t)span_count * sizeof(rf_steady_slot_span_t));
        if (!conv_spans) ok = false;
    }
    if (ok && point_count) {
        conv_points = rf_prim_cold_alloc(fast, RF_PRIM_HOT_POINTS,
                                         (size_t)point_count * sizeof(uint16_t));
        if (!conv_points) ok = false;
    }
    if (ok && P > 0) {
        memset(prim_state, 0, (size_t)P);
        memset(pre_slot, 0xFF, (size_t)P * sizeof(uint16_t));
        uint32_t R = 0;
        for (uint32_t s = 0; s < P; ++s) {
            const uint16_t cls = prim_map ? prim_map[pixels[s]] : 0;
            if (cls == (uint16_t)RF_REST_BACK_HIDDEN) {
                prim_class[s] = (uint8_t)RF_PRIM_CLASS_HIDDEN;
            } else if (cls >= (uint16_t)RF_REST_BACK_PARTIAL) {
                prim_class[s] = (uint8_t)RF_PRIM_CLASS_PARTIAL;
                R++;
            } else {
                prim_class[s] = (uint8_t)RF_PRIM_CLASS_NONE;
            }
        }
        if (R > 65535u) ok = false;
        if (ok && R > 0) {
            partial_slots = rf_psram_alloc((size_t)R * sizeof(uint16_t));
            compact_pre = rf_psram_alloc((size_t)RF_REST_LEVEL_COUNT * R *
                                         sizeof(uint16_t));
            compact_off = rf_psram_alloc((size_t)R * sizeof(uint32_t));
            compact_cnt = rf_psram_alloc((size_t)R * sizeof(uint16_t));
            if (!partial_slots || !compact_pre || !compact_off || !compact_cnt) ok = false;
        }
        if (ok && R > 0) {
            uint32_t r = 0;
            for (uint32_t s = 0; s < P; ++s) {
                if (prim_class[s] != (uint8_t)RF_PRIM_CLASS_PARTIAL) continue;
                const uint16_t cls = prim_map[pixels[s]];
                const uint32_t old_s = (uint32_t)cls - (uint32_t)RF_REST_BACK_PARTIAL;
                if (old_s >= nback || !pre_petal_all || !old_partial_off ||
                    !old_partial_cnt) {
                    ok = false;
                    break;
                }
                partial_slots[r] = (uint16_t)s;
                pre_slot[s] = (uint16_t)r;
                compact_off[r] = old_partial_off[old_s];
                compact_cnt[r] = old_partial_cnt[old_s];
                for (int level = 0; level < RF_REST_LEVEL_COUNT; ++level) {
                    compact_pre[(size_t)level * R + r] =
                        pre_petal_all[(size_t)level * nback + old_s];
                }
                r++;
            }
        }
        if (ok) {
            for (uint32_t si = 0; si < span_count; ++si) {
                const rf_steady_span_t *sp = &b.spans[si];
                const int count = (int)sp->x1 - (int)sp->x0;
                const uint32_t row_base = (uint32_t)sp->y * (uint32_t)APP_RENDER_W;
                const uint32_t slot =
                    rf_steady_slot_find(pixels, P, row_base + (uint32_t)sp->x0);
                if (slot == 0xFFFFFFFFu ||
                    slot + (uint32_t)count - 1u !=
                        rf_steady_slot_find(pixels, P,
                                            row_base + (uint32_t)sp->x1 - 1u)) {
                    ok = false;
                    break;
                }
                conv_spans[si].slot = (uint16_t)slot;
                conv_spans[si].count = (uint16_t)count;
            }
        }
        if (ok) {
            for (uint32_t qi = 0; qi < point_count; ++qi) {
                const rf_steady_point_t *pt = &b.points[qi];
                const uint32_t slot = rf_steady_slot_find(
                    pixels, P, (uint32_t)pt->y * (uint32_t)APP_RENDER_W +
                                   (uint32_t)pt->x);
                if (slot == 0xFFFFFFFFu) {
                    ok = false;
                    break;
                }
                conv_points[qi] = (uint16_t)slot;
            }
        }
        if (ok && span_count) {
            uint32_t cap_slots = 0;
            for (uint32_t si = 0; si < span_count; ++si) cap_slots += conv_spans[si].count;
            if (cap_slots) {
                flat_slots = rf_prim_cold_alloc(fast, RF_PRIM_HOT_SLOTS,
                                                (size_t)cap_slots * sizeof(uint16_t));
                if (!flat_slots) ok = false;
            }
            if (ok) {
                rf_steady_piece_t *groups[2] = {b.back, b.front};
                uint32_t counts[2] = {b.back_count, b.front_count};
                uint32_t used = 0;
                for (int g = 0; g < 2 && ok; ++g) {
                    for (uint32_t pi = 0; pi < counts[g]; ++pi) {
                        rf_steady_piece_t *pc = &groups[g][pi];
                        pc->slot_off = used;
                        uint32_t cnt = 0;
                        const uint32_t send = pc->span_off + pc->span_count;
                        for (uint32_t si = pc->span_off; si < send; ++si) {
                            const rf_steady_slot_span_t *sp = &conv_spans[si];
                            for (uint32_t k = 0; k < sp->count; ++k) {
                                const uint32_t s = (uint32_t)sp->slot + k;
                                if (g == 0 && prim_class &&
                                    prim_class[s] == (uint8_t)RF_PRIM_CLASS_HIDDEN) {
                                    continue;
                                }
                                if (used >= cap_slots) {
                                    ok = false;
                                    break;
                                }
                                flat_slots[used++] = (uint16_t)s;
                                cnt++;
                            }
                            if (!ok) break;
                        }
                        if (cnt > 65535u) ok = false;
                        pc->slot_count = (uint16_t)cnt;
                    }
                }
                flat_slot_count = used;
            }
        }
    }
    if (mask) rf_psram_free(mask);
    if (!ok) {
        rf_prim_hot_free(fast, RF_PRIM_HOT_SLOTS, flat_slots);
        rf_prim_hot_free(fast, RF_PRIM_HOT_PIXELS, pixels);
        rf_prim_hot_free(fast, RF_PRIM_HOT_BUF, prim_buf);
        rf_prim_hot_free(fast, RF_PRIM_HOT_STATE, prim_state);
        rf_prim_hot_free(fast, RF_PRIM_HOT_CLASS, prim_class);
        if (pre_slot) rf_psram_free(pre_slot);
        if (conv_spans) rf_psram_free(conv_spans);
        rf_prim_hot_free(fast, RF_PRIM_HOT_POINTS, conv_points);
        if (partial_slots) rf_psram_free(partial_slots);
        if (compact_pre) rf_psram_free(compact_pre);
        if (compact_off) rf_psram_free(compact_off);
        if (compact_cnt) rf_psram_free(compact_cnt);
        rf_steady_build_free(&b);
        return false;
    }
    rf_psram_free(b.spans);
    rf_psram_free(b.points);
    fast->rest_steady_spans = conv_spans;
    fast->rest_steady_span_count = span_count;
    fast->rest_steady_points = conv_points;
    fast->rest_steady_point_count = point_count;
    fast->rest_steady_slots = flat_slots;
    fast->rest_steady_slot_count = flat_slot_count;
    fast->rest_steady_back = b.back;
    fast->rest_steady_front = b.front;
    fast->rest_steady_back_count = b.back_count;
    fast->rest_steady_front_count = b.front_count;
    fast->rest_prim_pixels = pixels;
    fast->rest_prim_pixel_count = P;
    fast->rest_prim_buf = prim_buf;
    if (prim_buf) memset(prim_buf, 0, (size_t)P * sizeof(uint16_t));
    fast->rest_prim_state = prim_state;
    fast->rest_prim_class = prim_class;
    fast->rest_prim_pre_slot = pre_slot;
    fast->rest_partial_slots = partial_slots;
    fast->rest_partial_slot_count = partial_slots ? (uint32_t)0 : 0;
    if (partial_slots) {
        uint32_t R = 0;
        for (uint32_t s = 0; s < P; ++s) {
            if (prim_class[s] == (uint8_t)RF_PRIM_CLASS_PARTIAL) R++;
        }
        fast->rest_partial_slot_count = R;
    }
    fast->rest_pre_petal = compact_pre;
    fast->rest_petal_layers = petal_layers;
    fast->rest_petal_layer_count = total_layers;
    fast->rest_partial_off = compact_off;
    fast->rest_partial_cnt = compact_cnt;
    fast->rest_steady_ready = true;
    return true;
}

static inline uint16_t rf_prim_blend_fast(uint16_t old, unsigned inv,
                                          uint32_t rb_const, unsigned g_const)
{
    uint32_t rb = (((old & 0xf800U) << 8) | ((old & 31U) << 3)) * inv + rb_const;
    rb = (rb + 0x00010001U + ((rb >> 8) & 0x00ff00ffU)) >> 8;
    unsigned g = (((old >> 5) & 63U) << 2) * inv + g_const;
    g = (g + 1U + (g >> 8)) >> 8;
    return (uint16_t)(((rb & 0x00f80000U) >> 8) | ((g & 0xfcU) << 3) |
                      ((rb & 0xf8U) >> 3));
}

bool render_fast_rest_steady_confetti(render_ctx_t *ctx, float t, bool front)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !fast->active || !fast->rest_pass ||
        (fast->plate_mode != RF_PLATE_REST && fast->plate_mode != RF_PLATE_REST_TAP) ||
        ctx->coverage_mode || fast->bake ||
        !fast->rest_steady_ready || !fast->rest_prim_buf || !fast->rest_prim_state ||
        !fast->rest_prim_pixels || !fast->rest_prim_base ||
        !fast->rest_prim_level_base ||
        fast->tw != APP_RENDER_W || fast->th != APP_RENDER_H ||
        fast->stride != (size_t)APP_RENDER_W || !(t >= RF_STEADY_MIN_T) ||
        fast->rest_tick_active) {
        return false;
    }
    const rf_steady_piece_t *pieces =
        front ? fast->rest_steady_front : fast->rest_steady_back;
    const uint32_t piece_count = front ? fast->rest_steady_front_count
                                       : fast->rest_steady_back_count;
    if (!piece_count) return true;
    if (!pieces) return false;
    const uint16_t *points = fast->rest_steady_points;
    const uint16_t *slots_all = fast->rest_steady_slots;
    if ((fast->rest_steady_slot_count && !slots_all) ||
        (fast->rest_steady_point_count && !points)) {
        return false;
    }
    const uint64_t t0 = rf_now_us();
    uint16_t *buf = fast->rest_prim_buf;
    uint8_t *state = fast->rest_prim_state;
    const uint8_t *prim_class = fast->rest_prim_class;
    const uint32_t P = fast->rest_prim_pixel_count;
    if (!front) memset(state, 0, (size_t)P);
    const int level = fast->rest_level;
    const uint16_t *base = fast->rest_prim_level_base;
    const uint32_t R = fast->rest_partial_slot_count;
    const uint16_t *pre_slot = fast->rest_prim_pre_slot;
    const uint16_t *front_plate =
        (front && R && fast->rest_partial_plate)
            ? fast->rest_partial_plate + (size_t)level * R : NULL;
    uint32_t opaque = 0, blended = 0;
    for (uint32_t pi = 0; pi < piece_count; ++pi) {
        const rf_steady_piece_t *piece = &pieces[pi];
        float u = t - piece->t0;
        float tau = u - piece->t_land;
        float shim = 1.0f + 0.05f * sinf(tau * piece->twinkle + piece->flip_ph);
        float alpha = piece->base_alpha * shim;
        if (alpha > 1.0f) alpha = 1.0f;
        if (!(alpha > 0.012f)) continue;
        uint8_t a8 = rf_a8(alpha);
        if (!a8) continue;
        fast->stats.draws += piece->draws_base;
        const uint16_t *slots = slots_all + piece->slot_off;
        const uint32_t nslots = piece->slot_count;
        if (a8 == 255U) {
            const uint16_t pixel = (uint16_t)(((uint16_t)(piece->r & 0xf8U) << 8) |
                                              ((uint16_t)(piece->g & 0xfcU) << 3) |
                                              (uint16_t)(piece->b >> 3));
            for (uint32_t k = 0; k < nslots; ++k) {
                const uint32_t s = slots[k];
                state[s] = 1u;
                buf[s] = pixel;
            }
            opaque += nslots;
        } else {
            const unsigned a = a8;
            const unsigned inv = 255U - a;
            const uint32_t rb_const =
                (((uint32_t)piece->r * a) << 16) | ((uint32_t)piece->b * a);
            const unsigned g_const = (unsigned)piece->g * a;
            if (front && front_plate && pre_slot) {
                for (uint32_t k = 0; k < nslots; ++k) {
                    const uint32_t s = slots[k];
                    uint16_t initv = base[s];
                    const uint16_t r = pre_slot[s];
                    if (r < R) initv = front_plate[r];
                    const uint32_t keep = 0u - (uint32_t)(state[s] & 1u);
                    const uint16_t old = (uint16_t)(((uint32_t)buf[s] & keep) |
                                                    ((uint32_t)initv & ~keep));
                    state[s] = 1u;
                    buf[s] = rf_prim_blend_fast(old, inv, rb_const, g_const);
                }
            } else {
                for (uint32_t k = 0; k < nslots; ++k) {
                    const uint32_t s = slots[k];
                    const uint32_t keep = 0u - (uint32_t)(state[s] & 1u);
                    const uint16_t old = (uint16_t)(((uint32_t)buf[s] & keep) |
                                                    ((uint32_t)base[s] & ~keep));
                    state[s] = 1u;
                    buf[s] = rf_prim_blend_fast(old, inv, rb_const, g_const);
                }
            }
            blended += nslots;
        }
        if (piece->has_cross && alpha > 0.5f) {
            float ca = alpha;
            if (ca < 0.0f) ca = 0.0f;
            if (ca > 1.0f) ca = 1.0f;
            uint8_t cross_a = (uint8_t)(ca * 190.0f);
            uint8_t la = rf_a8((float)cross_a / 255.0f);
            if (la) {
                fast->stats.draws += 2;
                const uint16_t opaque_pixel = 0xFFFFu; /* rgb565(255,255,255) */
                const unsigned c_inv = 255u - (unsigned)la;
                const unsigned c_wa = 255u * (unsigned)la;
                const uint32_t point_end = piece->point_off + piece->point_count;
                for (uint32_t qi = piece->point_off; qi < point_end; ++qi) {
                    const uint32_t s = points[qi];
                    const uint8_t cls = prim_class[s];
                    if (!front && cls == (uint8_t)RF_PRIM_CLASS_HIDDEN) continue;
                    if (!(state[s] & 1u)) {
                        state[s] = 1u;
                        uint16_t initv = base[s];
                        if (front && front_plate && pre_slot) {
                            const uint16_t r = pre_slot[s];
                            if (r < R) initv = front_plate[r];
                        }
                        buf[s] = initv;
                    }
                    const uint16_t old = buf[s];
                    if (la == 255u) {
                        buf[s] = opaque_pixel;
                        opaque++;
                    } else {
                        const unsigned r = ((((unsigned)(old >> 11) & 31u) << 3) * c_inv +
                                            c_wa) / 255u;
                        const unsigned g = ((((unsigned)(old >> 5) & 63u) << 2) * c_inv +
                                            c_wa) / 255u;
                        const unsigned b = ((((unsigned)old & 31u) << 3) * c_inv +
                                            c_wa) / 255u;
                        buf[s] = (uint16_t)(((r & 0xf8u) << 8) |
                                            ((g & 0xfcu) << 3) | (b >> 3));
                        blended++;
                    }
                }
            }
        }
    }
    if (!front && R) {
        const uint16_t *partial_slots = fast->rest_partial_slots;
        const uint32_t *poff = fast->rest_partial_off;
        const uint16_t *pcnt = fast->rest_partial_cnt;
        const rf_petal_layer_t *layers = fast->rest_petal_layers;
        if (partial_slots && poff && pcnt && layers) {
            for (uint32_t r = 0; r < R; ++r) {
                const uint32_t s = partial_slots[r];
                if (!(state[s] & 1u)) continue;
                uint16_t value = buf[s];
                const uint32_t off = poff[r];
                const uint16_t n = pcnt[r];
                for (uint16_t j = 0; j < n; ++j) {
                    const rf_petal_layer_t *layer = &layers[off + j];
                    value = rf_texture_blend(value, layer->src, layer->raw_a, layer->tr,
                                             layer->tg, layer->tb, layer->ta,
                                             (layer->flags & 1u) != 0);
                }
                buf[s] = value;
            }
        }
    }
    fast->stats.opaque_px += opaque;
    fast->stats.blend_px += blended;
    fast->stats.prim_us += rf_since_us(t0);
    return true;
}

/* Walk the settled glinted mid and vignette plates between ambient levels
 * in place (delta chains are reversible), so early-tick baking can reuse the
 * runtime plates as the settled reference without two extra full plates. */
static void rf_rest_walk_mid_final(const struct render_fast *fast,
                                   uint16_t *mid_cur, uint16_t *final_cur,
                                   int *cur_level, int level)
{
    while (*cur_level < level) {
        const int l = ++*cur_level;
        const rf_delta_t *d = fast->rest_mid_deltas[l];
        uint32_t n = fast->rest_mid_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) mid_cur[d[i].idx] = d[i].next;
        d = fast->rest_final_deltas[l];
        n = fast->rest_final_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) final_cur[d[i].idx] = d[i].next;
    }
    while (*cur_level > level) {
        const int l = (*cur_level)--;
        const rf_delta_t *d = fast->rest_mid_deltas[l];
        uint32_t n = fast->rest_mid_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) mid_cur[d[i].idx] = d[i].prev;
        d = fast->rest_final_deltas[l];
        n = fast->rest_final_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) final_cur[d[i].idx] = d[i].prev;
    }
}

static void rf_rest_restore_level0(struct render_fast *fast, int mid_final_level,
                                   uint16_t *mid_cur, uint16_t *mid41_cur,
                                   uint16_t *final_cur)
{
    for (int l = mid_final_level; l >= 1; --l) {
        const rf_delta_t *d = fast->rest_mid_deltas[l];
        uint32_t n = fast->rest_mid_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) mid_cur[d[i].idx] = d[i].prev;
        d = fast->rest_final_deltas[l];
        n = fast->rest_final_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) final_cur[d[i].idx] = d[i].prev;
    }
    for (int l = RF_REST_LEVEL_COUNT - 1; l >= 1; --l) {
        const rf_delta_t *d = fast->rest_mid41_deltas[l];
        uint32_t n = fast->rest_mid41_delta_count[l];
        for (uint32_t i = 0; i < n; ++i) mid41_cur[d[i].idx] = d[i].prev;
    }
}

/* Materialize the per-level base colors and fixed overlay state ids for every
 * steady primitive slot. Replaces the runtime rest base plate and its delta
 * chain (kept only during bake) with a compact [24][P] array and precomputed
 * glint/vignette lookups for the fill and finish passes. */
static bool rf_build_rest_prim_tables(struct render_fast *fast, const uint16_t *base_cur)
{
    const uint32_t P = fast->rest_prim_pixel_count;
    if (!P) return true;
    if (!base_cur || !fast->rest_prim_pixels) return false;
    const uint32_t *pix = fast->rest_prim_pixels;
    const size_t table_count = (size_t)RF_REST_LEVEL_COUNT * (size_t)P;
    if (!fast->rest_prim_base) {
        fast->rest_prim_base = rf_psram_alloc(table_count * sizeof(uint16_t));
    }
    if (!fast->rest_prim_glint_packed) {
        fast->rest_prim_glint_packed = rf_psram_alloc((size_t)P * sizeof(uint32_t));
    }
    if (!fast->rest_prim_glint_id) {
        fast->rest_prim_glint_id = (uint16_t *)rf_prim_cold_alloc(
            fast, RF_PRIM_HOT_GLINT_ID, (size_t)P * sizeof(uint16_t));
    }
    if (!fast->rest_prim_vig_id) {
        fast->rest_prim_vig_id = (uint8_t *)rf_prim_cold_alloc(
            fast, RF_PRIM_HOT_VIG_ID, (size_t)P);
    }
    if (!fast->rest_prim_level_base) {
        fast->rest_prim_level_base = (uint16_t *)rf_prim_cold_alloc(
            fast, RF_PRIM_HOT_LEVEL_BASE, (size_t)P * sizeof(uint16_t));
    }
    if (!fast->rest_prim_base || !fast->rest_prim_glint_packed ||
        !fast->rest_prim_glint_id || !fast->rest_prim_vig_id ||
        !fast->rest_prim_level_base) {
        return false;
    }
    const uint32_t R = fast->rest_partial_slot_count;
    if (R && !fast->rest_partial_plate) {
        fast->rest_partial_plate = rf_psram_alloc((size_t)RF_REST_LEVEL_COUNT * R *
                                                  sizeof(uint16_t));
        if (!fast->rest_partial_plate) return false;
    }
    uint16_t *base = fast->rest_prim_base;
    uint16_t *top = base + (size_t)(RF_REST_LEVEL_COUNT - 1) * (size_t)P;
    for (uint32_t s = 0; s < P; ++s) top[s] = base_cur[pix[s]];
    for (int l = RF_REST_LEVEL_COUNT - 1; l >= 1; --l) {
        const uint16_t *cur = base + (size_t)l * (size_t)P;
        uint16_t *prev = base + (size_t)(l - 1) * (size_t)P;
        memcpy(prev, cur, (size_t)P * sizeof(uint16_t));
        const rf_delta_t *d = fast->rest_base_deltas[l];
        const uint32_t n = fast->rest_base_delta_count[l];
        if (!d || !n) continue;
        uint32_t di = 0;
        for (uint32_t s = 0; s < P && di < n; ++s) {
            const uint32_t idx = pix[s];
            while (di < n && d[di].idx < idx) ++di;
            if (di < n && d[di].idx == idx) prev[s] = d[di].prev;
        }
    }
    if (R && fast->rest_partial_slots && fast->rest_prim_pre_slot &&
        fast->rest_pre_petal && fast->rest_partial_plate) {
        const uint16_t *pslots = fast->rest_partial_slots;
        const uint16_t *pre_slot = fast->rest_prim_pre_slot;
        const uint16_t *pre = fast->rest_pre_petal;
        uint16_t *plate = fast->rest_partial_plate;
        for (uint32_t r = 0; r < R; ++r) {
            const uint32_t s = pslots[r];
            if (s >= P || !pre_slot || pre_slot[s] >= R) continue;
            for (int l = 0; l < RF_REST_LEVEL_COUNT; ++l) {
                const size_t bi = (size_t)l * (size_t)P + s;
                const size_t pi = (size_t)l * (size_t)R + r;
                plate[pi] = base[bi];
                base[bi] = pre[pi];
            }
        }
    }
    const rf_state_map_t *gm = &fast->glint_map;
    const rf_state_map_t *vm = &fast->vig_map;
    for (uint32_t s = 0; s < P; ++s) {
        const uint32_t idx = pix[s];
        const int x = (int)(idx % (uint32_t)APP_RENDER_W);
        const int y = (int)(idx / (uint32_t)APP_RENDER_W);
        uint16_t gid = 0;
        uint32_t packed = 0;
        if (gm->valid && gm->map && (unsigned)x < (unsigned)gm->w &&
            (unsigned)y < (unsigned)gm->h) {
            const uint32_t mi = (uint32_t)y * (uint32_t)gm->w + (uint32_t)x;
            const uint32_t id = gm->wide ? (uint32_t)((const uint16_t *)gm->map)[mi]
                                         : (uint32_t)((const uint8_t *)gm->map)[mi];
            if ((gm->wide && id == RF_STATE_RARE16) ||
                (!gm->wide && id == RF_STATE_RARE8)) {
                packed = rf_state_rare_packed_xy(gm, x, y);
                if (packed) gid = (uint16_t)RF_PRIM_GLINT_FALLBACK;
            } else if (id) {
                if (id <= gm->table_states && gm->table) {
                    gid = (uint16_t)id;
                } else {
                    packed = rf_state_packed_id(gm, id);
                    if (packed) gid = (uint16_t)RF_PRIM_GLINT_FALLBACK;
                }
            }
        }
        fast->rest_prim_glint_id[s] = gid;
        fast->rest_prim_glint_packed[s] =
            gid == RF_PRIM_GLINT_FALLBACK ? packed : 0u;
        uint8_t vid = 0;
        if (vm->valid && vm->map && vm->table16) {
            const uint32_t raw_vid = rf_vig_id_at(fast, x, y);
            if (raw_vid && raw_vid <= vm->table_states) {
                vid = (uint8_t)raw_vid;
            }
        }
        fast->rest_prim_vig_id[s] = vid;
    }
    memcpy(fast->rest_prim_level_base, base, (size_t)P * sizeof(uint16_t));
    return true;
}


#if defined(ESP_PLATFORM)
static inline uint32_t rf_bake_spiram_free(void)
{
    const size_t free_bytes = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    return (uint32_t)(free_bytes > UINT32_MAX ? UINT32_MAX : free_bytes);
}

static unsigned long rf_bake_stage_ms(uint64_t start_us, uint64_t end_us)
{
    const uint64_t delta = end_us >= start_us ? end_us - start_us : 0u;
    return (unsigned long)((delta + 500u) / 1000u);
}

static void rf_bake_rest_profile_log(
    uint64_t t0_us, uint64_t setup_us, uint64_t levels_us,
    uint64_t steady_us, uint64_t early_us, uint64_t end_us,
    uint32_t free_start, uint32_t free_setup, uint32_t free_levels,
    uint32_t free_steady, uint32_t free_early, uint32_t free_end)
{
    ESP_LOGI("flower",
             "flower_bake rest setup_ms=%lu levels_ms=%lu steady_ms=%lu "
             "early_ms=%lu free_start=%lu free_setup=%lu free_levels=%lu "
             "free_steady=%lu free_early=%lu free_end=%lu",
             rf_bake_stage_ms(t0_us, setup_us),
             rf_bake_stage_ms(setup_us, levels_us),
             rf_bake_stage_ms(levels_us, steady_us),
             rf_bake_stage_ms(steady_us, early_us),
             (unsigned long)free_start, (unsigned long)free_setup,
             (unsigned long)free_levels, (unsigned long)free_steady,
             (unsigned long)free_early, (unsigned long)free_end);
}
#endif

/* Bake rest plates from a scratch model advanced to REST.
 * Settled chain:
 *   base(level)  = bgd + hero480 + ambient(level) + shadows + petals
 *   mid(level)   = glints(31) over base(level)
 *   mid41(level) = glints(41) over base(level)      (rest + tap tail)
 *   final(level) = vignette(242) over mid(level)
 * Only level 0 is stored whole; adjacent levels use pixel deltas.
 * Back-confetti pixels that sit under settled petals are classified from a
 * probe pass (opaque cover -> skip; partial edge -> pre-petal patch + recorded
 * petal layer chain). Early rest ticks before petal landing settles are baked
 * per tick including live confetti primitives, stored as deltas against the
 * settled chain at that tick's ambient level. Sheen always stays live. */
static void rf_bake_rest_plates(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx->fast;
#if defined(ESP_PLATFORM)
    const uint64_t prof_t0 = (uint64_t)esp_timer_get_time();
    const uint32_t prof_free_start = rf_bake_spiram_free();
    uint64_t prof_t_setup = prof_t0;
    uint64_t prof_t_levels = prof_t0;
    uint64_t prof_t_steady = prof_t0;
    uint64_t prof_t_early = prof_t0;
    uint32_t prof_free_setup = prof_free_start;
    uint32_t prof_free_levels = prof_free_start;
    uint32_t prof_free_steady = prof_free_start;
    uint32_t prof_free_early = prof_free_start;
#endif
    app_game_config_t config = {APP_RENDER_W, APP_RENDER_H};
    app_game_handle_t game = NULL;
    if (app_game_create(&config, &game) != APP_GAME_OK) {
#if defined(ESP_PLATFORM)
        rf_bake_rest_profile_log(
            prof_t0, prof_t_setup, prof_t_levels, prof_t_steady, prof_t_early,
            (uint64_t)esp_timer_get_time(), prof_free_start, prof_free_setup,
            prof_free_levels, prof_free_steady, prof_free_early,
            rf_bake_spiram_free());
#endif
        return;
    }
    const app_flower_info_t *info = app_game_flower_info(game);
    if (!info) {
        app_game_destroy(&game);
#if defined(ESP_PLATFORM)
        rf_bake_rest_profile_log(
            prof_t0, prof_t_setup, prof_t_levels, prof_t_steady, prof_t_early,
            (uint64_t)esp_timer_get_time(), prof_free_start, prof_free_setup,
            prof_free_levels, prof_free_steady, prof_free_early,
            rf_bake_spiram_free());
#endif
        return;
    }
    const app_flower_timeline_t *tl = &info->timeline;
    const int first_tick = (int)ceilf((tl->land_deadline - tl->wake) * 30.0f - 1e-4f);
    app_game_snapshot_t early_snaps[RF_REST_EARLY_TICKS];
    int early_levels[RF_REST_EARLY_TICKS];
    bool early_have[RF_REST_EARLY_TICKS];
    memset(early_have, 0, sizeof(early_have));
    memset(early_snaps, 0, sizeof(early_snaps));
    memset(early_levels, 0, sizeof(early_levels));
    int early_found = 0;
    const float settle_t = 8.0f;
    app_game_snapshot_t settled_snap;
    memset(&settled_snap, 0, sizeof(settled_snap));
    bool reached_rest = false;
    app_game_gesture_shake(game);
    for (int i = 0; i < 600; ++i) {
        app_game_snapshot_t snap = app_game_read(game);
        if (snap.phase == APP_PHASE_REST) {
            int tk = (int)lroundf((snap.design_t - tl->wake) * 30.0f);
            int rel = tk - first_tick;
            if (rel >= 0 && rel < RF_REST_EARLY_TICKS && !early_have[rel]) {
                early_snaps[rel] = snap;
                early_have[rel] = true;
                float amb = 0.45f * snap.hero_a * (0.9f + 0.1f * sinf(snap.design_t * 2.2f));
                int level = (int)rf_a8(amb) - RF_REST_LEVEL_BASE;
                early_levels[rel] =
                    (level >= 0 && level < RF_REST_LEVEL_COUNT) ? level : -1;
                if (rel + 1 > early_found) early_found = rel + 1;
            }
            if (snap.design_t >= settle_t) {
                settled_snap = snap;
                reached_rest = true;
                break;
            }
        }
        app_game_update(game);
    }
    if (!reached_rest) {
        app_game_destroy(&game);
#if defined(ESP_PLATFORM)
        rf_bake_rest_profile_log(
            prof_t0, prof_t_setup, prof_t_levels, prof_t_steady, prof_t_early,
            (uint64_t)esp_timer_get_time(), prof_free_start, prof_free_setup,
            prof_free_levels, prof_free_steady, prof_free_early,
            rf_bake_spiram_free());
#endif
        return;
    }

    const size_t plate_bytes = (size_t)RF_PLATE_PIXELS * sizeof(uint16_t);
    uint16_t *base_cur = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *mid_cur = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *mid41_cur = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *final_cur = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *work_base = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *work_aux = rf_psram_aligned_alloc(plate_bytes);
    bool ok = base_cur && mid_cur && mid41_cur && final_cur && work_base && work_aux;

    uint16_t *probe_plate = NULL;
    uint8_t *probe_mask = NULL;
    uint16_t *prim_map = NULL;
    uint32_t *back_idx = NULL;
    uint16_t *layer_slot = NULL;
    uint16_t *pre_petal_all = NULL;
    uint32_t *partial_off = NULL;
    uint16_t *partial_cnt = NULL;
    rf_petal_layer_t *petal_layers = NULL;
    rf_layer_tmp_t *layer_records = NULL;
    int32_t *layer_head = NULL;
    int32_t *layer_tail = NULL;
    uint32_t nback = 0;
    uint32_t total_layers = 0;
    const uint32_t layer_cap = 8192u;

    uint16_t *saved_target = fast->target;
    size_t saved_stride = fast->stride;
    int saved_w = fast->tw, saved_h = fast->th;
    bool saved_active = fast->active, saved_bake = fast->bake;
    bool saved_suppress = fast->suppress, saved_rest_pass = fast->rest_pass;
    int saved_cam_x = ctx->cam_x, saved_cam_y = ctx->cam_y;
    ctx->cam_x = 0;
    ctx->cam_y = 0;
    const app_flower_palette_t *pal = &info->palette;
    Color bgd = {pal->bgd[0], pal->bgd[1], pal->bgd[2], 255};
    uint16_t bgd_px = rf_rgb565(bgd);
    fast->stride = APP_RENDER_W;
    fast->tw = APP_RENDER_W;
    fast->th = APP_RENDER_H;
    fast->active = true;
    fast->bake = true;
    fast->suppress = false;
    fast->rest_pass = false;
    fast->prim_back = false;
    fast->probe_mask = NULL;
    fast->layer_rec_active = false;
    fast->capture_pre_petal = false;
    const Rectangle full = {0.0f, 0.0f, (float)APP_RENDER_W, (float)APP_RENDER_H};
    const Vector2 origin = {0.0f, 0.0f};

    /* Overlay state maps are built once in rf_bake_plates before the post
     * bake; a failed map build disables the rest plate bake as before. */
    if (ok && !fast->rest_ready) ok = false;

    /* 1. Probe settled rest back-confetti primitive footprint. */
    if (ok) {
        probe_plate = rf_psram_aligned_alloc(plate_bytes);
        probe_mask = rf_psram_alloc((size_t)RF_PLATE_PIXELS);
        if (!probe_plate || !probe_mask) {
            ok = false;
        } else {
            memset(probe_plate, 0, plate_bytes);
            memset(probe_mask, 0, (size_t)RF_PLATE_PIXELS);
            fast->target = probe_plate;
            fast->bake = false;
            fast->suppress = true;
            fast->probe_mask = probe_mask;
            render_draw_burst_layer(ctx, game, &settled_snap, true, true);
            fast->probe_mask = NULL;
            fast->suppress = false;
            fast->bake = true;
            for (int i = 0; i < RF_PLATE_PIXELS; ++i) {
                if (probe_mask[i] & 1u) nback++;
            }
            if (nback) {
                prim_map = rf_psram_alloc((size_t)RF_PLATE_PIXELS * sizeof(uint16_t));
                back_idx = rf_psram_alloc((size_t)nback * sizeof(uint32_t));
                layer_slot = rf_psram_alloc((size_t)RF_PLATE_PIXELS * sizeof(uint16_t));
                pre_petal_all = rf_psram_alloc((size_t)RF_REST_LEVEL_COUNT * nback *
                                               sizeof(uint16_t));
                partial_off = rf_psram_alloc((size_t)nback * sizeof(uint32_t));
                partial_cnt = rf_psram_alloc((size_t)nback * sizeof(uint16_t));
                if (!prim_map || !back_idx || !layer_slot || !pre_petal_all ||
                    !partial_off || !partial_cnt) {
                    ok = false;
                } else {
                    memset(prim_map, 0, (size_t)RF_PLATE_PIXELS * sizeof(uint16_t));
                    memset(layer_slot, 0xFF, (size_t)RF_PLATE_PIXELS * sizeof(uint16_t));
                    uint32_t s = 0;
                    for (int i = 0; i < RF_PLATE_PIXELS; ++i) {
                        if ((probe_mask[i] & 1u) && s < nback) {
                            back_idx[s] = (uint32_t)i;
                            layer_slot[i] = (uint16_t)s;
                            s++;
                        }
                    }
                    nback = s;
                }
            }
            rf_psram_free(probe_plate);
            probe_plate = NULL;
            rf_psram_free(probe_mask);
            probe_mask = NULL;
        }
    }
    if (ok && nback) {
        layer_records = rf_psram_alloc((size_t)layer_cap * sizeof(rf_layer_tmp_t));
        layer_head = rf_psram_alloc((size_t)nback * sizeof(int32_t));
        layer_tail = rf_psram_alloc((size_t)nback * sizeof(int32_t));
        if (!layer_records || !layer_head || !layer_tail) {
            ok = false;
        } else {
            for (uint32_t s = 0; s < nback; ++s) {
                layer_head[s] = -1;
                layer_tail[s] = -1;
            }
            fast->rest_back_idx_bake = back_idx;
            fast->rest_back_count = nback;
            fast->rest_pre_petal = pre_petal_all;
            fast->layer_records = layer_records;
            fast->layer_rec_slot = layer_slot;
            fast->layer_head = layer_head;
            fast->layer_tail = layer_tail;
            fast->layer_record_count = 0;
            fast->layer_record_cap = layer_cap;
            fast->layer_rec_overflow = false;
        }
    }

#if defined(ESP_PLATFORM)
    prof_t_setup = (uint64_t)esp_timer_get_time();
    prof_free_setup = rf_bake_spiram_free();
#endif

    /* 2. Bake settled ambient-level chain: base, glint mid and vignette
     * final plates, capturing petal layers at level 0 and the pre-petal patch
     * for every probed pixel. */
    if (ok) {
        fast->target = work_base;
        fast->bake = true;
        fast->suppress = false;
        size_t delta_budget = (size_t)6U * 1024U * 1024U;
        for (int level = 0; level < RF_REST_LEVEL_COUNT && ok; ++level) {
            fast->target = work_base;
            rf_fill_flat(fast, bgd_px);
            render_fast_blit(ctx, ctx->hero.atlas.texture, ctx->hero_src[APP_RENDER_HERO_480],
                             false, false, full, origin, 0.0f, (Color){255, 255, 255, 255});
            render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_AMBIENT],
                             false, false, full, origin, 0.0f,
                             (Color){255, 255, 255, (uint8_t)(RF_REST_LEVEL_BASE + level)});
            fast->capture_pre_petal = (nback > 0);
            fast->capture_level = level;
            fast->layer_rec_active = (level == 0 && nback > 0);
            render_draw_burst_layer(ctx, game, &settled_snap, true, true);
            fast->layer_rec_active = false;
            fast->capture_pre_petal = false;
            /* Only two scratch plates: work_aux cycles mid -> final -> mid41
             * while work_base stays the level base. */
            memcpy(work_aux, work_base, plate_bytes);
            fast->target = work_aux;
            render_fast_blit(ctx, ctx->hero.atlas.texture,
                             ctx->hero_src[APP_RENDER_HERO_GLINTS], false, false, full,
                             origin, 0.0f, (Color){255, 255, 255, 31});
            if (level > 0 &&
                !rf_make_deltas(work_aux, mid_cur, &delta_budget,
                                &fast->rest_mid_deltas[level],
                                &fast->rest_mid_delta_count[level])) {
                ok = false;
                break;
            }
            memcpy(mid_cur, work_aux, plate_bytes);
            fast->target = work_aux;
            render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_VIGNETTE],
                             false, false, full, origin, 0.0f, (Color){255, 255, 255, 242});
            if (level > 0 &&
                !rf_make_deltas(work_aux, final_cur, &delta_budget,
                                &fast->rest_final_deltas[level],
                                &fast->rest_final_delta_count[level])) {
                ok = false;
                break;
            }
            memcpy(final_cur, work_aux, plate_bytes);
            memcpy(work_aux, work_base, plate_bytes);
            fast->target = work_aux;
            render_fast_blit(ctx, ctx->hero.atlas.texture,
                             ctx->hero_src[APP_RENDER_HERO_GLINTS], false, false, full,
                             origin, 0.0f, (Color){255, 255, 255, 41});
            if (level > 0 &&
                (!rf_make_deltas(work_base, base_cur, &delta_budget,
                                 &fast->rest_base_deltas[level],
                                 &fast->rest_base_delta_count[level]) ||
                 !rf_make_deltas(work_aux, mid41_cur, &delta_budget,
                                 &fast->rest_mid41_deltas[level],
                                 &fast->rest_mid41_delta_count[level]))) {
                ok = false;
                break;
            }
            memcpy(base_cur, work_base, plate_bytes);
            memcpy(mid41_cur, work_aux, plate_bytes);
        }
        if (ok && fast->layer_rec_overflow) ok = false;
    }
    fast->rest_pre_petal = NULL;
    fast->rest_back_idx_bake = NULL;
    fast->rest_back_count = 0;

#if defined(ESP_PLATFORM)
    prof_t_levels = (uint64_t)esp_timer_get_time();
    prof_free_levels = rf_bake_spiram_free();
#endif

    /* 3. Classify back-confetti pixels under settled petals. */
    if (ok && nback) {
        for (uint32_t s = 0; s < nback; ++s) {
            uint32_t idx = back_idx[s];
            bool hidden = false;
            uint32_t cnt = 0;
            for (int32_t r = layer_head[s]; r >= 0; r = layer_records[r].next) {
                cnt++;
                if (layer_records[r].raw_a == 255u && layer_records[r].ta == 255u) {
                    hidden = true;
                }
            }
            if (hidden) prim_map[idx] = (uint16_t)RF_REST_BACK_HIDDEN;
            else if (cnt) total_layers += cnt;
        }
        if (total_layers) {
            petal_layers = rf_psram_alloc((size_t)total_layers * sizeof(rf_petal_layer_t));
            if (!petal_layers) ok = false;
        }
        if (ok) {
            uint32_t cur = 0;
            for (uint32_t s = 0; s < nback; ++s) {
                uint32_t idx = back_idx[s];
                if (prim_map[idx] == (uint16_t)RF_REST_BACK_HIDDEN) continue;
                uint32_t cnt = 0;
                for (int32_t r = layer_head[s]; r >= 0; r = layer_records[r].next) cnt++;
                if (!cnt) continue;
                partial_off[s] = cur;
                partial_cnt[s] = (uint16_t)cnt;
                prim_map[idx] = (uint16_t)(RF_REST_BACK_PARTIAL + s);
                for (int32_t r = layer_head[s]; r >= 0; r = layer_records[r].next) {
                    rf_petal_layer_t *layer = &petal_layers[cur++];
                    layer->src = layer_records[r].src;
                    layer->raw_a = layer_records[r].raw_a;
                    layer->tr = layer_records[r].tr;
                    layer->tg = layer_records[r].tg;
                    layer->tb = layer_records[r].tb;
                    layer->ta = layer_records[r].ta;
                    layer->flags = layer_records[r].flags;
                }
            }
        }
    }
    fast->layer_rec_active = false;
    fast->layer_records = NULL;
    fast->layer_rec_slot = NULL;
    fast->layer_head = NULL;
    fast->layer_tail = NULL;
    if (layer_slot) {
        rf_psram_free(layer_slot);
        layer_slot = NULL;
    }
    if (layer_records) {
        rf_psram_free(layer_records);
        layer_records = NULL;
    }
    if (layer_head) {
        rf_psram_free(layer_head);
        layer_head = NULL;
    }
    if (layer_tail) {
        rf_psram_free(layer_tail);
        layer_tail = NULL;
    }

    /* 3b. Build the compact steady program and primitive tables now, then
     * release all bake-only inputs/base plates before early-tick baking so the
     * post-sway + sway-ready + rest bake sequence fits in device PSRAM. */
    if (ok) {
        const bool steady_ok =
            rf_build_steady_confetti(fast, game, &settled_snap, prim_map, nback,
                                     pre_petal_all, petal_layers, total_layers,
                                     partial_off, partial_cnt);
        if (steady_ok) {
            petal_layers = NULL; /* owned by fast->rest_petal_layers */
            if (!rf_build_rest_prim_tables(fast, base_cur)) ok = false;
        } else {
            ok = false;
        }
        if (base_cur) {
            rf_psram_free(base_cur);
            base_cur = NULL;
        }
        for (int l = 0; l < RF_REST_LEVEL_COUNT; ++l) {
            if (fast->rest_base_deltas[l]) {
                rf_psram_free(fast->rest_base_deltas[l]);
                fast->rest_base_deltas[l] = NULL;
            }
            fast->rest_base_delta_count[l] = 0;
        }
        if (prim_map) { rf_psram_free(prim_map); prim_map = NULL; }
        if (back_idx) { rf_psram_free(back_idx); back_idx = NULL; }
        if (pre_petal_all) { rf_psram_free(pre_petal_all); pre_petal_all = NULL; }
        if (partial_off) { rf_psram_free(partial_off); partial_off = NULL; }
        if (partial_cnt) { rf_psram_free(partial_cnt); partial_cnt = NULL; }
    }

#if defined(ESP_PLATFORM)
    prof_t_steady = (uint64_t)esp_timer_get_time();
    prof_free_steady = rf_bake_spiram_free();
#endif

    /* 4. Bake exact early rest ticks (glinted mid + final) as deltas against
     * the settled chain at each tick ambient level. The runtime mid/final
     * plates are walked to the tick level in place; two scratch plates build
     * tick mid/final. */
    int settled_level = RF_REST_LEVEL_COUNT - 1;
    if (ok && early_found > 0) {
        size_t early_budget = (size_t)8U * 1024U * 1024U;
        for (int rel = 0; rel < early_found && ok; ++rel) {
            if (!early_have[rel]) continue;
            int level = early_levels[rel];
            if (level < 0) continue;
            rf_rest_walk_mid_final(fast, mid_cur, final_cur, &settled_level, level);
            fast->target = work_base;
            fast->bake = false;
            fast->suppress = false;
            fast->rest_pass = false;
            fast->prim_back = false;
            fast->probe_mask = NULL;
            fast->layer_rec_active = false;
            fast->capture_pre_petal = false;
            rf_fill_flat(fast, bgd_px);
            render_fast_blit(ctx, ctx->hero.atlas.texture, ctx->hero_src[APP_RENDER_HERO_480],
                             false, false, full, origin, 0.0f, (Color){255, 255, 255, 255});
            render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_AMBIENT],
                             false, false, full, origin, 0.0f,
                             (Color){255, 255, 255, (uint8_t)(RF_REST_LEVEL_BASE + level)});
            render_draw_burst_layer(ctx, game, &early_snaps[rel], true, true);
            fast->target = work_base;
            render_fast_blit(ctx, ctx->hero.atlas.texture,
                             ctx->hero_src[APP_RENDER_HERO_GLINTS], false, false, full,
                             origin, 0.0f, (Color){255, 255, 255, 31});
            memcpy(work_aux, work_base, plate_bytes);
            fast->target = work_aux;
            render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_VIGNETTE],
                             false, false, full, origin, 0.0f, (Color){255, 255, 255, 242});
            const uint16_t *tick_mid = work_base;
            const uint16_t *tick_final = work_aux;
            const uint16_t *settled_mid = mid_cur;
            const uint16_t *settled_final = final_cur;
            uint32_t cnt = 0, nruns = 0, ndiff = 0;
            for (int i = 0; i < RF_PLATE_PIXELS; ++i) {
                if (tick_mid[i] != settled_mid[i] || tick_final[i] != settled_final[i]) {
                    if (cnt == 0 || tick_mid[i - 1] == settled_mid[i - 1] ||
                        tick_final[i - 1] == settled_final[i - 1]) {
                        nruns++;
                    }
                    if (tick_final[i] != tick_mid[i]) ndiff++;
                    cnt++;
                }
            }
            fast->rest_ticks[rel].level = level;
            fast->rest_ticks[rel].valid = true;
            if (cnt && (cnt > 65535u || nruns > 65535u)) {
                ok = false;
                break;
            }
            if (cnt) {
                const uint32_t words = (cnt + 31u) >> 5;
                size_t bytes = (size_t)nruns * sizeof(rf_tick_run_t) +
                               (size_t)cnt * sizeof(uint16_t) +
                               (size_t)ndiff * sizeof(uint16_t) +
                               (size_t)words * sizeof(uint32_t);
                if (bytes > early_budget) {
                    ok = false;
                    break;
                }
                rf_tick_run_t *runs = rf_psram_alloc((size_t)nruns * sizeof(rf_tick_run_t));
                uint16_t *mid = rf_psram_alloc((size_t)cnt * sizeof(uint16_t));
                uint16_t *final_diff = ndiff
                    ? rf_psram_alloc((size_t)ndiff * sizeof(uint16_t)) : NULL;
                uint32_t *final_bits = rf_psram_alloc((size_t)words * sizeof(uint32_t));
                if (!runs || !mid || (ndiff && !final_diff) || !final_bits) {
                    if (runs) rf_psram_free(runs);
                    if (mid) rf_psram_free(mid);
                    if (final_diff) rf_psram_free(final_diff);
                    if (final_bits) rf_psram_free(final_bits);
                    ok = false;
                    break;
                }
                memset(final_bits, 0, (size_t)words * sizeof(uint32_t));
                uint32_t k = 0, ri = 0, di = 0;
                for (int i = 0; i < RF_PLATE_PIXELS; ++i) {
                    if (tick_mid[i] != settled_mid[i] || tick_final[i] != settled_final[i]) {
                        if (ri == 0 || runs[ri - 1u].idx + runs[ri - 1u].count != (uint32_t)i) {
                            runs[ri].idx = (uint32_t)i;
                            runs[ri].count = 0;
                            runs[ri].off = (uint16_t)k;
                            ri++;
                        }
                        runs[ri - 1u].count++;
                        mid[k] = tick_mid[i];
                        if (tick_final[i] != tick_mid[i]) {
                            final_bits[k >> 5] |= 1u << (k & 31u);
                            final_diff[di++] = tick_final[i];
                        }
                        k++;
                    }
                }
                fast->rest_ticks[rel].runs = runs;
                fast->rest_ticks[rel].run_count = ri;
                fast->rest_ticks[rel].mid = mid;
                fast->rest_ticks[rel].final_diff = final_diff;
                fast->rest_ticks[rel].final_bits = final_bits;
                fast->rest_ticks[rel].final_diff_count = di;
                fast->rest_ticks[rel].count = cnt;
                fast->rest_ticks[rel].used = true;
                early_budget -= bytes;
            } else {
                fast->rest_ticks[rel].runs = NULL;
                fast->rest_ticks[rel].run_count = 0;
                fast->rest_ticks[rel].mid = NULL;
                fast->rest_ticks[rel].final_diff = NULL;
                fast->rest_ticks[rel].final_bits = NULL;
                fast->rest_ticks[rel].final_diff_count = 0;
                fast->rest_ticks[rel].count = 0;
                fast->rest_ticks[rel].used = false;
            }
        }
    }

#if defined(ESP_PLATFORM)
    prof_t_early = (uint64_t)esp_timer_get_time();
    prof_free_early = rf_bake_spiram_free();
#endif

    fast->target = saved_target;
    fast->stride = saved_stride;
    fast->tw = saved_w;
    fast->th = saved_h;
    fast->active = saved_active;
    fast->bake = saved_bake;
    fast->suppress = saved_suppress;
    fast->rest_pass = saved_rest_pass;
    fast->prim_back = false;
    fast->probe_mask = NULL;
    fast->layer_rec_active = false;
    fast->capture_pre_petal = false;
    ctx->cam_x = saved_cam_x;
    ctx->cam_y = saved_cam_y;

    if (ok) {
        if (work_base) { rf_psram_free(work_base); work_base = NULL; }
        if (work_aux) { rf_psram_free(work_aux); work_aux = NULL; }
        rf_rest_restore_level0(fast, settled_level, mid_cur, mid41_cur, final_cur);
        fast->rest_mid_cur = mid_cur;
        mid_cur = NULL;
        fast->rest_mid41_cur = mid41_cur;
        mid41_cur = NULL;
        fast->rest_final_cur = final_cur;
        final_cur = NULL;
        fast->rest_tick_count = early_found;
        fast->rest_tick_active = NULL;
        fast->rest_level = 0;
    }
    if (!ok) {
        rf_rest_free(fast);
    }
    if (probe_plate) rf_psram_free(probe_plate);
    if (probe_mask) rf_psram_free(probe_mask);
    if (prim_map) rf_psram_free(prim_map);
    if (back_idx) rf_psram_free(back_idx);
    if (layer_slot) rf_psram_free(layer_slot);
    if (pre_petal_all) rf_psram_free(pre_petal_all);
    if (partial_off) rf_psram_free(partial_off);
    if (partial_cnt) rf_psram_free(partial_cnt);
    if (petal_layers) rf_psram_free(petal_layers);
    if (layer_records) rf_psram_free(layer_records);
    if (layer_head) rf_psram_free(layer_head);
    if (layer_tail) rf_psram_free(layer_tail);
    if (work_base) rf_psram_free(work_base);
    if (work_aux) rf_psram_free(work_aux);
    if (base_cur) rf_psram_free(base_cur);
    if (mid_cur) rf_psram_free(mid_cur);
    if (mid41_cur) rf_psram_free(mid41_cur);
    if (final_cur) rf_psram_free(final_cur);
    memset(&fast->stats, 0, sizeof(fast->stats));
    app_game_destroy(&game);
#if defined(ESP_PLATFORM)
    rf_bake_rest_profile_log(
        prof_t0, prof_t_setup, prof_t_levels, prof_t_steady, prof_t_early,
        (uint64_t)esp_timer_get_time(), prof_free_start, prof_free_setup,
        prof_free_levels, prof_free_steady, prof_free_early,
        rf_bake_spiram_free());
#endif
}

/* Bake the pre-sway SWAY_READY chains for ambient alpha levels matching rest.
 * Layers: bgd -> hero480(opaque) -> ambient(a8 = 92+level) -> glints(31) or
 * glints(41) (tap tail). No shadows/petals/confetti are live once
 * scatter_done; vignette(242) is a shared full-screen pass. */
static void rf_bake_sway_ready_plates(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx->fast;
    const app_flower_info_t *info = app_game_flower_default();
    if (!info) return;
    const size_t plate_bytes = (size_t)RF_PLATE_PIXELS * sizeof(uint16_t);
    uint16_t *work_base = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *work_mid = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *work_mid41 = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *mid_cur = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *mid41_cur = rf_psram_aligned_alloc(plate_bytes);
    uint16_t *final_cur = rf_psram_aligned_alloc(plate_bytes);
    bool ok = work_base && work_mid && work_mid41 && mid_cur && mid41_cur && final_cur;

    uint16_t *saved_target = fast->target;
    size_t saved_stride = fast->stride;
    int saved_w = fast->tw, saved_h = fast->th;
    bool saved_active = fast->active, saved_bake = fast->bake;
    bool saved_suppress = fast->suppress, saved_rest_pass = fast->rest_pass;
    int saved_plate_mode = fast->plate_mode;
    const uint16_t *saved_plate_mid = fast->plate_mid_cur;
    ctx->cam_x = 0;
    ctx->cam_y = 0;
    const app_flower_palette_t *pal = &info->palette;
    Color bgd = {pal->bgd[0], pal->bgd[1], pal->bgd[2], 255};
    uint16_t bgd_px = rf_rgb565(bgd);
    fast->stride = APP_RENDER_W;
    fast->tw = APP_RENDER_W;
    fast->th = APP_RENDER_H;
    fast->active = true;
    fast->bake = true;
    fast->suppress = false;
    fast->rest_pass = false;
    fast->plate_mode = RF_PLATE_NONE;
    fast->plate_mid_cur = NULL;
    fast->rest_tick_active = NULL;
    const Rectangle full = {0.0f, 0.0f, (float)APP_RENDER_W, (float)APP_RENDER_H};
    const Vector2 origin = {0.0f, 0.0f};
    size_t budget = (size_t)6U * 1024U * 1024U;
    for (int level = 0; level < RF_REST_LEVEL_COUNT && ok; ++level) {
        fast->target = work_base;
        rf_fill_flat(fast, bgd_px);
        render_fast_blit(ctx, ctx->hero.atlas.texture, ctx->hero_src[APP_RENDER_HERO_480],
                         false, false, full, origin, 0.0f, (Color){255, 255, 255, 255});
        render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_AMBIENT],
                         false, false, full, origin, 0.0f,
                         (Color){255, 255, 255, (uint8_t)(RF_REST_LEVEL_BASE + level)});
        memcpy(work_mid, work_base, plate_bytes);
        fast->target = work_mid;
        render_fast_blit(ctx, ctx->hero.atlas.texture,
                         ctx->hero_src[APP_RENDER_HERO_GLINTS], false, false, full,
                         origin, 0.0f, (Color){255, 255, 255, 31});
        memcpy(work_mid41, work_base, plate_bytes);
        fast->target = work_mid41;
        render_fast_blit(ctx, ctx->hero.atlas.texture,
                         ctx->hero_src[APP_RENDER_HERO_GLINTS], false, false, full,
                         origin, 0.0f, (Color){255, 255, 255, 41});
        /* Reuse work_base as the final (vignette over mid31) scratch. */
        memcpy(work_base, work_mid, plate_bytes);
        fast->target = work_base;
        render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_VIGNETTE],
                         false, false, full, origin, 0.0f, (Color){255, 255, 255, 242});
        if (level > 0) {
            if (!rf_make_deltas(work_mid, mid_cur, &budget,
                                &fast->sway_mid_deltas[level],
                                &fast->sway_mid_delta_count[level]) ||
                !rf_make_deltas(work_mid41, mid41_cur, &budget,
                                &fast->sway_mid41_deltas[level],
                                &fast->sway_mid41_delta_count[level]) ||
                !rf_make_deltas(work_base, final_cur, &budget,
                                &fast->sway_final_deltas[level],
                                &fast->sway_final_delta_count[level])) {
                ok = false;
                break;
            }
        }
        memcpy(mid_cur, work_mid, plate_bytes);
        memcpy(mid41_cur, work_mid41, plate_bytes);
        memcpy(final_cur, work_base, plate_bytes);
    }
    fast->target = saved_target;
    fast->stride = saved_stride;
    fast->tw = saved_w;
    fast->th = saved_h;
    fast->active = saved_active;
    fast->bake = saved_bake;
    fast->suppress = saved_suppress;
    fast->rest_pass = saved_rest_pass;
    fast->plate_mode = saved_plate_mode;
    fast->plate_mid_cur = saved_plate_mid;
    if (work_base) rf_psram_free(work_base);
    if (work_mid) rf_psram_free(work_mid);
    if (work_mid41) rf_psram_free(work_mid41);
    if (ok) {
        fast->sway_mid_cur = mid_cur;
        fast->sway_mid41_cur = mid41_cur;
        fast->sway_final_cur = final_cur;
        mid_cur = NULL;
        mid41_cur = NULL;
        final_cur = NULL;
        fast->sway_level = RF_REST_LEVEL_COUNT - 1;
        fast->sway_ready = true;
        /* The bake loop leaves the delta buffers at the last level; replay
         * the chain back to level 0 so runtime walks always start aligned. */
        rf_sway_set_level(fast, 0);
    } else {
        for (int i = 0; i < RF_REST_LEVEL_COUNT; ++i) {
            if (fast->sway_mid_deltas[i]) rf_psram_free(fast->sway_mid_deltas[i]);
            if (fast->sway_mid41_deltas[i]) rf_psram_free(fast->sway_mid41_deltas[i]);
            if (fast->sway_final_deltas[i]) rf_psram_free(fast->sway_final_deltas[i]);
            fast->sway_mid_deltas[i] = NULL;
            fast->sway_mid41_deltas[i] = NULL;
            fast->sway_final_deltas[i] = NULL;
            fast->sway_mid_delta_count[i] = 0;
            fast->sway_mid41_delta_count[i] = 0;
            fast->sway_final_delta_count[i] = 0;
        }
        if (mid_cur) rf_psram_free(mid_cur);
        if (mid41_cur) rf_psram_free(mid41_cur);
        if (final_cur) rf_psram_free(final_cur);
        fast->sway_ready = false;
    }
}

/* Post-sway plates, four 64B-aligned blocks total:
 *   p1 (mid41 slice) = sway_bg + hero480 + soft(242)
 *   p2 (mid26)  = p1 + glints(26)
 *   p3 (final26)= p2 + vignette(242)
 *   p4 (mid31)  = p1 + glints(31)
 *   p1 (mid41)  = p1 + glints(41) in place
 * Prefer one contiguous 4-plate aligned allocation so PSRAM fragmentation
 * cannot fail the bake; fall back to four separate aligned allocations. */
static void rf_bake_post_sway_plates(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx->fast;
    const app_flower_info_t *info = app_game_flower_default();
    if (!info) return;
    const size_t plate_bytes = (size_t)RF_PLATE_PIXELS * sizeof(uint16_t);
    uint16_t *mid26 = NULL, *final26 = NULL, *mid31 = NULL, *mid41 = NULL;
    uint16_t *block = NULL;
    bool contig = false;
    bool ok = false;
    uint8_t fail_stage = 0;
    block = rf_psram_aligned_alloc(plate_bytes * 4u);
    if (block) {
        const size_t pixels = (size_t)RF_PLATE_PIXELS;
        mid26 = block;
        final26 = block + pixels;
        mid31 = block + pixels * 2u;
        mid41 = block + pixels * 3u;
        contig = true;
        ok = true;
    } else {
        uint16_t **slots[4] = {&mid41, &mid26, &final26, &mid31};
        for (int i = 0; i < 4; ++i) {
            *slots[i] = rf_psram_aligned_alloc(plate_bytes);
            if (!*slots[i]) {
                fail_stage = (uint8_t)(i + 1);
                break;
            }
        }
        ok = fail_stage == 0;
    }
    fast->post_alloc_mode = ok ? (contig ? 1u : 2u) : 0u;
    fast->post_fail_stage = ok ? 0u : fail_stage;
    if (!ok) {
        if (contig) {
            if (block) rf_psram_free(block);
        } else {
            if (mid26) rf_psram_free(mid26);
            if (final26) rf_psram_free(final26);
            if (mid31) rf_psram_free(mid31);
            if (mid41) rf_psram_free(mid41);
        }
        fast->post_ready = false;
        fast->post_contiguous = false;
        return;
    }
    uint16_t *p1 = mid41;

    uint16_t *saved_target = fast->target;
    size_t saved_stride = fast->stride;
    int saved_w = fast->tw, saved_h = fast->th;
    bool saved_active = fast->active, saved_bake = fast->bake;
    bool saved_suppress = fast->suppress, saved_rest_pass = fast->rest_pass;
    int saved_plate_mode = fast->plate_mode;
    const uint16_t *saved_plate_mid = fast->plate_mid_cur;
    ctx->cam_x = 0;
    ctx->cam_y = 0;
    const app_flower_palette_t *pal = &info->palette;
    Color sway_bg = {pal->sway_bg[0], pal->sway_bg[1], pal->sway_bg[2], 255};
    uint16_t bg_px = rf_rgb565(sway_bg);
    fast->sway_bg_px = bg_px;
    fast->stride = APP_RENDER_W;
    fast->tw = APP_RENDER_W;
    fast->th = APP_RENDER_H;
    fast->active = true;
    fast->bake = true;
    fast->suppress = false;
    fast->rest_pass = false;
    fast->plate_mode = RF_PLATE_NONE;
    fast->plate_mid_cur = NULL;
    fast->rest_tick_active = NULL;
    const Rectangle full = {0.0f, 0.0f, (float)APP_RENDER_W, (float)APP_RENDER_H};
    const Vector2 origin = {0.0f, 0.0f};

    /* p1: sway_bg + hero480 + soft(242). */
    fast->target = p1;
    rf_fill_flat(fast, bg_px);
    render_fast_blit(ctx, ctx->hero.atlas.texture, ctx->hero_src[APP_RENDER_HERO_480],
                     false, false, full, origin, 0.0f, (Color){255, 255, 255, 255});
    render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_SOFT],
                     false, false, full, origin, 0.0f, (Color){255, 255, 255, 242});
    /* p2: copy(p1) + glints(26) -> mid26. */
    memcpy(mid26, p1, plate_bytes);
    fast->target = mid26;
    render_fast_blit(ctx, ctx->hero.atlas.texture,
                     ctx->hero_src[APP_RENDER_HERO_GLINTS], false, false, full,
                     origin, 0.0f, (Color){255, 255, 255, 26});
    /* p3: copy(p2) + vignette(242) -> final26. */
    memcpy(final26, mid26, plate_bytes);
    fast->target = final26;
    render_fast_blit(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_VIGNETTE],
                     false, false, full, origin, 0.0f, (Color){255, 255, 255, 242});
    /* p4: copy(p1) + glints(31) -> mid31. */
    memcpy(mid31, p1, plate_bytes);
    fast->target = mid31;
    render_fast_blit(ctx, ctx->hero.atlas.texture,
                     ctx->hero_src[APP_RENDER_HERO_GLINTS], false, false, full,
                     origin, 0.0f, (Color){255, 255, 255, 31});
    /* p1 in place: glints(41) over base -> mid41. */
    fast->target = p1;
    render_fast_blit(ctx, ctx->hero.atlas.texture,
                     ctx->hero_src[APP_RENDER_HERO_GLINTS], false, false, full,
                     origin, 0.0f, (Color){255, 255, 255, 41});

    fast->target = saved_target;
    fast->stride = saved_stride;
    fast->tw = saved_w;
    fast->th = saved_h;
    fast->active = saved_active;
    fast->bake = saved_bake;
    fast->suppress = saved_suppress;
    fast->rest_pass = saved_rest_pass;
    fast->plate_mode = saved_plate_mode;
    fast->plate_mid_cur = saved_plate_mid;
    fast->post_mid26 = mid26;
    fast->post_final26 = final26;
    fast->post_mid31 = mid31;
    fast->post_mid41 = mid41;
    fast->post_contiguous = contig;
    fast->post_ready = true;
}

static void rf_build_sheen_tables(struct render_fast *fast, render_ctx_t *ctx)
{
    for (int i = 0; i < RF_SHEEN_TABLE_COUNT; ++i) {
        rf_sheen_table_free(&fast->sheen_tables[i]);
    }
    if (!fast->rest_ready || !ctx) return;
    static const int frames[2] = {APP_RENDER_FX_SHEEN_BASE, APP_RENDER_FX_SHEEN_THIN};
    static const int widths[2] = {760, 700};
    static const int heights[2] = {46, 14};
    for (int i = 0; i < RF_SHEEN_TABLE_COUNT; ++i) {
        if (frames[i] < 0 || frames[i] >= APP_RENDER_FX_FRAME_COUNT) continue;
        const Rectangle src = ctx->fx_src[frames[i]];
        const int source_x = (int)src.x, source_y = (int)src.y;
        const rf_frame_t *fr =
            rf_lookup(fast, ctx->fx.atlas.texture.id, source_x, source_y);
        if (!fr || (int)src.width != (int)fr->w || (int)src.height != (int)fr->h) {
            continue;
        }
        const float w = (float)widths[i], h = (float)heights[i];
        (void)rf_sheen_table_build(&fast->sheen_tables[i], &fast->atlases[fr->atlas],
                                   (int)fr->atlas, source_x, source_y, (int)fr->w,
                                   (int)fr->h, fr->opaque != 0, w, h, 34.0f, w * 0.5f,
                                   h * 0.5f);
    }
}

static bool rf_petal_meta_match(const rf_petal_table_t *t, int source_x, int source_y,
                                int sw, int sh, int atlas_idx, bool frame_opaque,
                                bool flip_x, float adw, float adh, float rotation,
                                float origin_x, float origin_y, unsigned tr, unsigned tg,
                                unsigned tb)
{
    return t->valid && t->source_x == source_x && t->source_y == source_y &&
           t->sw == sw && t->sh == sh && t->atlas_idx == atlas_idx &&
           t->frame_opaque == frame_opaque && t->flip_x == flip_x &&
           t->adw == adw && t->adh == adh && t->rotation == rotation &&
           t->origin_x == origin_x && t->origin_y == origin_y &&
           t->tint_r == (uint8_t)tr && t->tint_g == (uint8_t)tg &&
           t->tint_b == (uint8_t)tb;
}

void render_fast_prepare_sway_petals(render_ctx_t *ctx, app_game_handle_t game)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast || !ctx || !game || fast->petal_tables_ready) return;
    fast->petal_tables_ready = true;
    for (int i = 0; i < RF_PETAL_TABLE_COUNT; ++i) {
        rf_petal_table_free(&fast->petal_tables[i]);
    }
    uint32_t np = app_game_sway_petal_count(game);
    if (np > APP_RENDER_MAX_SWAY_PETALS) np = APP_RENDER_MAX_SWAY_PETALS;
    int built = 0;
    for (uint32_t i = 0; i < np && built < RF_PETAL_TABLE_COUNT; ++i) {
        app_sway_petal_t p;
        if (!app_game_sway_petal_at(game, i, &p)) continue;
        uint8_t pv = p.pv;
        if (pv >= APP_FX_PETAL_VARIANTS) pv = 0;
        int ww = (int)lroundf(p.w);
        if (ww < 2) ww = 2;
        int hh = (int)lroundf((float)ww * app_fx_petal_aspect[pv]);
        if (hh < 2) hh = 2;
        int tier = APP_FX_PETAL_TIERS - 1;
        for (int ti = 0; ti < APP_FX_PETAL_TIERS; ++ti) {
            if ((int)app_fx_petal_tier_width[ti] >= ww) {
                tier = ti;
                break;
            }
        }
        const Rectangle src = ctx->petal_src[0][pv][tier];
        const int source_x = (int)src.x, source_y = (int)src.y;
        const int sw = (int)src.width, sh = (int)src.height;
        const rf_frame_t *fr =
            rf_lookup(fast, ctx->petals.atlas.texture.id, source_x, source_y);
        if (!fr || sw != (int)fr->w || sh != (int)fr->h) continue;
        const rf_atlas_t *atlas = &fast->atlases[fr->atlas];
        if (!atlas->valid) continue;
        const float adw = (float)ww, adh = (float)hh;
        const float origin_x = adw * 0.5f, origin_y = adh * 0.5f;
        const float lr_rot = p.rot + ((i % 2u == 0u) ? 14.0f : -14.0f);
        const float rots[4] = {p.rot, p.rot + 2.0f, lr_rot, lr_rot - 4.0f};
        for (int ri = 0; ri < 4 && built < RF_PETAL_TABLE_COUNT; ++ri) {
            const float rot_param = -rots[ri];
            bool dup = false;
            for (int j = 0; j < built; ++j) {
                if (rf_petal_meta_match(&fast->petal_tables[j], source_x, source_y,
                                        sw, sh, fr->atlas, fr->opaque != 0,
                                        p.flip != 0, adw, adh, rot_param, origin_x,
                                        origin_y, p.tint[0], p.tint[1], p.tint[2])) {
                    dup = true;
                    break;
                }
            }
            if (dup) continue;
            rf_petal_table_t *t = &fast->petal_tables[built];
            if (rf_petal_table_build(t, atlas, fr->atlas, source_x, source_y, sw, sh,
                                     fr->opaque != 0, p.flip != 0, adw, adh,
                                     rot_param, origin_x, origin_y, p.tint[0],
                                     p.tint[1], p.tint[2])) {
                built++;
            } else {
                rf_petal_table_free(t);
            }
        }
    }
#if !defined(ESP_PLATFORM)
    if (getenv("FLOWER_FAST_DEBUG")) {
        uint64_t petal_b = 0;
        uint32_t petal_px = 0;
        for (int i = 0; i < RF_PETAL_TABLE_COUNT; ++i) {
            const rf_petal_table_t *t = &fast->petal_tables[i];
            if (!t->valid) continue;
            petal_b += (uint64_t)t->span_count * sizeof(rf_sheen_span_t) +
                       (uint64_t)t->pix_count * (sizeof(uint16_t) + 1u);
            petal_px += t->pix_count;
        }
        fprintf(stderr,
                "RFDEBUG petals built=%d tables=%d px=%u bytes=%llu live=%zu peak=%zu hot=%zu\n",
                built, (int)RF_PETAL_TABLE_COUNT, petal_px,
                (unsigned long long)petal_b, s_rf_alloc_live, s_rf_alloc_peak,
                s_rf_hot_live);
    }
#endif
}

static const rf_petal_table_t *rf_petal_lookup(
    const struct render_fast *fast, const rf_frame_t *fr, int source_x, int source_y,
    int sw, int sh, bool flip_x, float adw, float adh, float rotation, float origin_x,
    float origin_y, float dest_x, float dest_y, unsigned tr, unsigned tg, unsigned tb,
    int *shift_x, int *shift_y)
{
    const bool frame_opaque = fr->opaque != 0;
    for (int i = 0; i < RF_PETAL_TABLE_COUNT; ++i) {
        const rf_petal_table_t *t = &fast->petal_tables[i];
        if (!rf_petal_meta_match(t, source_x, source_y, sw, sh, (int)fr->atlas,
                                 frame_opaque, flip_x, adw, adh, rotation, origin_x,
                                 origin_y, tr, tg, tb)) {
            continue;
        }
        const double dxv = (double)dest_x - (double)t->canon_dest_x;
        const double dyv = (double)dest_y - (double)t->canon_dest_y;
        const double rx = round(dxv), ry = round(dyv);
        if (fabs(dxv - rx) > 1e-6 || fabs(dyv - ry) > 1e-6) continue;
        if (rx < -32768.0 || rx > 32767.0 || ry < -32768.0 || ry > 32767.0) continue;
        *shift_x = (int)rx;
        *shift_y = (int)ry;
        return t;
    }
    return NULL;
}

static bool rf_sway_capture_petal(struct render_fast *fast, Texture2D tex,
                                  Rectangle src, bool flip_x, bool flip_y,
                                  Rectangle dest, Vector2 origin, float rotation,
                                  Color tint)
{
    if (!fast->sway_petal_capture) return false;
    if (flip_y || !tint.a || !src.width || !src.height || !dest.width ||
        !dest.height || (int)src.width <= 0 || (int)src.height <= 0) {
        fast->sway_petal_failed = true;
        return true;
    }
    const int source_x = (int)src.x, source_y = (int)src.y;
    const rf_frame_t *fr = rf_lookup(fast, tex.id, source_x, source_y);
    if (!fr || (int)src.width != (int)fr->w || (int)src.height != (int)fr->h) {
        fast->sway_petal_failed = true;
        return true;
    }
    const rf_atlas_t *atlas = &fast->atlases[fr->atlas];
    if (!atlas->valid) {
        fast->sway_petal_failed = true;
        return true;
    }
    int psx = 0, psy = 0;
    const rf_petal_table_t *pt = rf_petal_lookup(
        fast, fr, source_x, source_y, (int)src.width, (int)src.height, flip_x,
        fabsf(dest.width), fabsf(dest.height), rotation, origin.x, origin.y,
        dest.x, dest.y, tint.r, tint.g, tint.b, &psx, &psy);
    if (!pt) {
        fast->sway_petal_failed = true;
        return true;
    }
    const int ti = (int)(pt - fast->petal_tables);
    if (ti < 0 || ti >= RF_PETAL_TABLE_COUNT ||
        fast->sway_petal_pending_count >= RF_SWAY_MAX_PETAL_PENDING) {
        fast->sway_petal_failed = true;
        return true;
    }
    rf_petal_pending_t *p = &fast->sway_petal_pending[fast->sway_petal_pending_count++];
    p->table = ti;
    p->shift_x = psx;
    p->shift_y = psy;
    p->ta = tint.a;
    return true;
}

static void rf_petal_table_apply(struct render_fast *fast, const rf_petal_table_t *t,
                                 int sx, int sy, unsigned ta)
{
    uint16_t *target = fast->target;
    const unsigned tr = t->tint_r, tg = t->tint_g, tb = t->tint_b;
    uint32_t opaque = 0, blended = 0;
    for (uint32_t si = 0; si < t->span_count; ++si) {
        const rf_sheen_span_t *sp = &t->spans[si];
        const int y = (int)sp->y + sy;
        if (y < 0) continue;
        if (y >= APP_RENDER_H) break;
        const int xa0 = (int)sp->x0 + sx;
        int k0 = 0, k1 = (int)sp->count;
        if (xa0 < 0) k0 = -xa0;
        if (xa0 + k1 > APP_RENDER_W) k1 = APP_RENDER_W - xa0;
        if (k0 >= k1) continue;
        uint16_t *row = target + (size_t)y * (size_t)APP_RENDER_W + (size_t)(xa0 + k0);
        const uint16_t *rgb = t->rgb + sp->off + (uint32_t)k0;
        const uint8_t *ap = t->alpha + sp->off + (uint32_t)k0;
        const int n = k1 - k0;
        for (int k = 0; k < n; ++k) {
            const unsigned raw_a = ap[k];
            const uint16_t srcp = rgb[k];
            if (raw_a == 255U && ta == 255U) {
                row[k] = rf_tint565(srcp, tr, tg, tb);
                ++opaque;
            } else {
                row[k] = rf_texture_blend(row[k], srcp, raw_a, tr, tg, tb, ta, false);
                ++blended;
            }
        }
    }
    fast->stats.draws++;
    fast->stats.scanned_px += t->pix_count;
    fast->stats.opaque_px += opaque;
    fast->stats.blend_px += blended;
}

#if !defined(ESP_PLATFORM)
static size_t rf_state_map_bytes(const rf_state_map_t *m)
{
    if (!m || !m->valid) return 0;
    const size_t entries = (size_t)m->table_states + (m->table_id0 ? 1u : 0u);
    const size_t table_bytes = m->table16
        ? (size_t)m->table_states * RF_STATE_TABLE16_BYTES
        : entries * RF_STATE_TABLE_BYTES;
    const size_t rare_bytes = m->rare_packed_all
        ? (size_t)m->rare_all * sizeof(uint32_t) : 0u;
    return (size_t)m->w * (size_t)m->h * (m->wide ? 2u : 1u) +
           (size_t)m->state_count * sizeof(uint32_t) +
           table_bytes +
           rare_bytes +
           (size_t)m->state_count + 1u +
           (size_t)m->state_count * sizeof(uint32_t);
}

static void rf_debug_memory(struct render_fast *fast)
{
    const size_t plate = (size_t)RF_PLATE_PIXELS * sizeof(uint16_t);
    size_t nplates = 0;
    if (fast->show_plate) nplates++;
    if (fast->rest_base_cur) nplates++;
    if (fast->rest_mid_cur) nplates++;
    if (fast->rest_mid41_cur) nplates++;
    if (fast->rest_final_cur) nplates++;
    if (fast->sway_mid_cur) nplates++;
    if (fast->sway_mid41_cur) nplates++;
    if (fast->sway_final_cur) nplates++;
    if (fast->post_mid26) nplates++;
    if (fast->post_final26) nplates++;
    if (fast->post_mid31) nplates++;
    if (fast->post_mid41) nplates++;
    uint64_t rest_d = 0, sway_d = 0, post_d = 0, tick_d = 0, sheen_b = 0, steady_b = 0;
    for (int i = 0; i < RF_REST_LEVEL_COUNT; ++i) {
        rest_d += (uint64_t)(fast->rest_base_delta_count[i] +
                             fast->rest_mid_delta_count[i] +
                             fast->rest_mid41_delta_count[i] +
                             fast->rest_final_delta_count[i]) * sizeof(rf_delta_t);
        sway_d += (uint64_t)(fast->sway_mid_delta_count[i] +
                             fast->sway_mid41_delta_count[i] +
                             fast->sway_final_delta_count[i]) * sizeof(rf_delta_t);
    }
    for (int i = 0; i < fast->rest_tick_count; ++i) {
        const rf_rest_tick_t *tk = &fast->rest_ticks[i];
        tick_d += (uint64_t)tk->run_count * sizeof(rf_tick_run_t) +
                  (uint64_t)tk->count * sizeof(uint16_t) +
                  (uint64_t)tk->final_diff_count * sizeof(uint16_t) +
                  (uint64_t)((tk->count + 31u) >> 5) * sizeof(uint32_t);
    }
    for (int i = 0; i < RF_SHEEN_TABLE_COUNT; ++i) {
        const rf_sheen_table_t *t = &fast->sheen_tables[i];
        if (!t->valid) continue;
        sheen_b += (uint64_t)t->span_count * sizeof(rf_sheen_span_t) +
                   (uint64_t)t->pix_count +
                   (uint64_t)(t->packed_fb ? t->pix_count * sizeof(uint32_t) : 0u) +
                   (uint64_t)t->state_count * sizeof(uint32_t) +
                   (uint64_t)t->state_count * RF_STATE_TABLE_BYTES;
    }
    steady_b = (uint64_t)fast->rest_steady_back_count * sizeof(rf_steady_piece_t) +
               (uint64_t)fast->rest_steady_front_count * sizeof(rf_steady_piece_t) +
               (uint64_t)fast->rest_steady_span_count * sizeof(rf_steady_slot_span_t) +
               (uint64_t)fast->rest_steady_point_count * sizeof(uint16_t) +
               (uint64_t)fast->rest_steady_slot_count * sizeof(uint16_t) +
               (uint64_t)fast->rest_prim_pixel_count *
                   (sizeof(uint32_t) + sizeof(uint16_t) + 2u + sizeof(uint16_t) +
                    RF_REST_LEVEL_COUNT * sizeof(uint16_t) + sizeof(uint16_t) +
                    sizeof(uint16_t) + sizeof(uint16_t) + sizeof(uint32_t) +
                    sizeof(uint8_t)) +
               (uint64_t)fast->rest_partial_slot_count *
                   (sizeof(uint16_t) + sizeof(uint32_t) + sizeof(uint16_t) +
                    RF_REST_LEVEL_COUNT * 2u * sizeof(uint16_t)) +
               (uint64_t)fast->rest_petal_layer_count * sizeof(rf_petal_layer_t);
    const size_t gmap = rf_state_map_bytes(&fast->glint_map);
    const size_t vmap = rf_state_map_bytes(&fast->vig_map);
    const size_t smap = rf_state_map_bytes(&fast->soft_map);
    const size_t cmap = rf_state_map_bytes(&fast->scrim_map);
    for (int i = 0; i < RF_SHEEN_TABLE_COUNT; ++i) {
        const rf_sheen_table_t *t = &fast->sheen_tables[i];
        fprintf(stderr, "RFDEBUG sheen_table %d valid=%d spans=%u pix=%u states=%u states_ptr=%p packed=%p rows=%d\n",
                i, (int)t->valid, (unsigned)t->span_count, (unsigned)t->pix_count,
                (unsigned)t->state_count, (void *)t->states, (void *)t->packed_fb, (int)t->rows);
    }
    fprintf(stderr,
            "RFDEBUG mem sizeof_fast=%zu live=%zu peak=%zu hot=%zu calls=%zu plates=%zu*%zu=%zu "
            "rest_d=%llu sway_d=%llu post_d=%llu tick_d=%llu sheen=%llu steady=%llu\n",
            sizeof(*fast), s_rf_alloc_live, s_rf_alloc_peak, s_rf_hot_live, s_rf_alloc_calls, nplates,
            plate, nplates * plate, (unsigned long long)rest_d,
            (unsigned long long)sway_d, (unsigned long long)post_d,
            (unsigned long long)tick_d, (unsigned long long)sheen_b,
            (unsigned long long)steady_b);
    fprintf(stderr,
            "RFDEBUG maps glint=%zu(states=%u,rare=%u,wide=%d,zero=%u,tab=%u,rare_px=%u,noop=%u) "
            "vig=%zu(states=%u,rare=%u,nz=%u) soft=%zu(states=%u,rare=%u,nz=%u) "
            "scrim=%zu(states=%u,rare=%u,nz=%u) rest_ready=%d "
            "sway_ready=%d post_ready=%d steady_P=%u R=%u layers=%u back=%u front=%u "
            "slots=%u sheen_pix=%u/%u\n",
            gmap, (unsigned)fast->glint_map.state_count, (unsigned)fast->glint_map.rare_count,
            (int)fast->glint_map.wide, (unsigned)fast->glint_map.count_zero,
            (unsigned)fast->glint_map.count_tab, (unsigned)fast->glint_map.count_rare,
            (unsigned)fast->glint_map.count_noop,
            vmap, (unsigned)fast->vig_map.state_count,
            (unsigned)fast->vig_map.rare_count, (unsigned)fast->vig_map.nonzero_pixels,
            smap, (unsigned)fast->soft_map.state_count,
            (unsigned)fast->soft_map.rare_count, (unsigned)fast->soft_map.nonzero_pixels,
            cmap, (unsigned)fast->scrim_map.state_count,
            (unsigned)fast->scrim_map.rare_count, (unsigned)fast->scrim_map.nonzero_pixels,
            (int)fast->rest_ready, (int)fast->sway_ready, (int)fast->post_ready,
            (unsigned)fast->rest_prim_pixel_count, (unsigned)fast->rest_partial_slot_count,
            (unsigned)fast->rest_petal_layer_count,
            (unsigned)fast->rest_steady_back_count,
            (unsigned)fast->rest_steady_front_count,
            (unsigned)fast->rest_steady_slot_count,
            (unsigned)fast->sheen_tables[0].pix_count,
            (unsigned)fast->sheen_tables[1].pix_count);
    for (int i = 0; i < fast->rest_tick_count; ++i) {
        fprintf(stderr, "RFDEBUG tick %d level=%d count=%u valid=%d\n", i,
                fast->rest_ticks[i].level, fast->rest_ticks[i].count,
                fast->rest_ticks[i].valid);
    }
    /* Chain and tick breakdown (debug only). */
    {
        uint64_t bc = 0, mc = 0, m41c = 0, fc = 0, smc = 0, sm41c = 0, pmc = 0, pfc = 0;
        for (int i = 1; i < RF_REST_LEVEL_COUNT; ++i) {
            bc += fast->rest_base_delta_count[i];
            mc += fast->rest_mid_delta_count[i];
            m41c += fast->rest_mid41_delta_count[i];
            fc += fast->rest_final_delta_count[i];
            smc += fast->sway_mid_delta_count[i];
            sm41c += fast->sway_mid41_delta_count[i];
        }
        fprintf(stderr,
                "RFDEBUG chains rest(base=%llu mid=%llu mid41=%llu final=%llu) "
                "sway(mid=%llu mid41=%llu) post(mid=%llu final=%llu)\n",
                (unsigned long long)bc, (unsigned long long)mc,
                (unsigned long long)m41c, (unsigned long long)fc,
                (unsigned long long)smc, (unsigned long long)sm41c,
                (unsigned long long)pmc, (unsigned long long)pfc);
        uint64_t entries = 0, runs = 0, eq = 0, inprim = 0;
        for (int i = 0; i < fast->rest_tick_count; ++i) {
            const rf_rest_tick_t *tk = &fast->rest_ticks[i];
            if (!tk->count) continue;
            runs += tk->run_count;
            entries += tk->count;
            for (uint32_t ri = 0; ri < tk->run_count; ++ri) {
                const rf_tick_run_t *r = &tk->runs[ri];
                for (uint32_t k = 0; k < r->count; ++k) {
                    const uint32_t e = (uint32_t)r->off + k;
                    if (rf_tick_final_at(tk, e) == tk->mid[e]) eq++;
                    if (rf_prim_slot_lookup(fast, r->idx + k) >= 0) inprim++;
                }
            }
        }
        fprintf(stderr,
                "RFDEBUG tickstats entries=%llu runs=%llu mid_eq_final=%llu "
                "tick_entries_in_prim=%llu\n",
                (unsigned long long)entries,
                (unsigned long long)runs, (unsigned long long)eq,
                (unsigned long long)inprim);
    }
}
#endif

static void rf_bake_plates_rest(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx->fast;
    /* Post is baked first while PSRAM is least fragmented, then sway-ready
     * and rest (whose transient peaks were reduced to fit after post/sway),
     * then show (smallest transient). The overlay state maps must already
     * exist (built in rf_bake_plates on Host or render_fast_init_early on
     * device). */
    uint32_t fb = 0, lb = 0;
    uint64_t t0;
    rf_mem_snap(&fb, &lb);
    fast->bake_free_before[0] = fb;
    fast->bake_largest_before[0] = lb;
    t0 = rf_now_us();
    rf_bake_post_sway_plates(ctx);
    fast->init_post_ms = rf_since_us(t0) / 1000U;
    rf_mem_snap(&fb, &lb);
    fast->bake_free_after[0] = fb;
    fast->bake_largest_after[0] = lb;

    rf_mem_snap(&fb, &lb);
    fast->bake_free_before[2] = fb;
    fast->bake_largest_before[2] = lb;
    t0 = rf_now_us();
    rf_bake_sway_ready_plates(ctx);
    fast->init_sway_ms = rf_since_us(t0) / 1000U;
    rf_mem_snap(&fb, &lb);
    fast->bake_free_after[2] = fb;
    fast->bake_largest_after[2] = lb;

    rf_mem_snap(&fb, &lb);
    fast->bake_free_before[1] = fb;
    fast->bake_largest_before[1] = lb;
    t0 = rf_now_us();
    rf_bake_rest_plates(ctx);
    fast->init_rest_ms = rf_since_us(t0) / 1000U;
    rf_mem_snap(&fb, &lb);
    fast->bake_free_after[1] = fb;
    fast->bake_largest_after[1] = lb;
    /* Ambient is only consumed by the sway/rest plate bakes. */
    rf_state_map_free(&fast->ambient_map);

    rf_mem_snap(&fb, &lb);
    fast->bake_free_before[3] = fb;
    fast->bake_largest_before[3] = lb;
    t0 = rf_now_us();
    rf_bake_show_plate(ctx);
    fast->init_show_ms = rf_since_us(t0) / 1000U;
    rf_mem_snap(&fb, &lb);
    fast->bake_free_after[3] = fb;
    fast->bake_largest_after[3] = lb;
#if defined(ESP_PLATFORM)
    if (!fast->rest_ready || !fast->sway_ready || !fast->post_ready ||
        !fast->rest_steady_ready) {
        ESP_LOGE("flower",
                 "flower_fast bake_fail rest=%u sway=%u post=%u steady=%u "
                 "post_stage=%u free_spiram=%lu largest_spiram=%lu "
                 "free_internal=%lu",
                 fast->rest_ready ? 1u : 0u, fast->sway_ready ? 1u : 0u,
                 fast->post_ready ? 1u : 0u, fast->rest_steady_ready ? 1u : 0u,
                 (unsigned)fast->post_fail_stage,
                 (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
                 (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
#endif
    memset(&fast->stats, 0, sizeof(fast->stats));
#if !defined(ESP_PLATFORM)
    if (getenv("FLOWER_FAST_DEBUG")) {
        struct render_fast *f = ctx->fast;
        uint64_t rest_d = 0, sway_d = 0, post_d = 0, tick_d = 0;
        for (int i = 0; i < RF_REST_LEVEL_COUNT; ++i) {
            rest_d += (uint64_t)(f->rest_base_delta_count[i] + f->rest_mid_delta_count[i] +
                                 f->rest_mid41_delta_count[i] +
                                 f->rest_final_delta_count[i]) * sizeof(rf_delta_t);
            sway_d += (uint64_t)(f->sway_mid_delta_count[i] +
                                 f->sway_mid41_delta_count[i] +
                                 f->sway_final_delta_count[i]) * sizeof(rf_delta_t);
        }
        for (int i = 0; i < f->rest_tick_count; ++i) {
            tick_d += (uint64_t)f->rest_ticks[i].run_count * sizeof(rf_tick_run_t) +
                      (uint64_t)f->rest_ticks[i].count * sizeof(uint32_t);
        }
        fprintf(stderr,
                "RFDEBUG plates=7680000? rest_d=%llu sway_d=%llu post_d=%llu tick_d=%llu "
                "tick_count=%d sheen_pix=%u/%u steady_P=%u R=%u layers=%u back=%u front=%u\n",
                (unsigned long long)rest_d, (unsigned long long)sway_d,
                (unsigned long long)post_d, (unsigned long long)tick_d, f->rest_tick_count,
                f->sheen_tables[0].pix_count, f->sheen_tables[1].pix_count,
                f->rest_prim_pixel_count, f->rest_partial_slot_count,
                f->rest_petal_layer_count, f->rest_steady_back_count,
                f->rest_steady_front_count);
        for (int i = 0; i < f->rest_tick_count; ++i) {
            fprintf(stderr, "RFDEBUG tick %d level=%d count=%u valid=%d\n", i,
                    f->rest_ticks[i].level, f->rest_ticks[i].count, f->rest_ticks[i].valid);
        }
    }
#endif
}

static void rf_bake_plates(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx->fast;
    /* Build overlay state maps once so every plate bake can use the compact
     * state-table passes. */
    fast->rest_ready = rf_build_overlay_luts(ctx, fast, true);
    rf_bake_plates_rest(ctx);
}

static struct render_fast *rf_open_fast(render_ctx_t *ctx)
{
    if (!ctx) return NULL;
    struct render_fast *fast = calloc(1, sizeof(*fast));
    if (!fast) return NULL;
    rf_hash_clear(fast);
    if (!rf_atlas_open(fast, 0, "petals.dat", ctx->petals.atlas.texture.id) ||
        !rf_atlas_open(fast, 1, "hero.dat", ctx->hero.atlas.texture.id) ||
        !rf_atlas_open(fast, 2, "fx.dat", ctx->fx.atlas.texture.id)) {
        for (int i = 0; i < RF_ATLAS_COUNT; ++i) {
            if (fast->atlases[i].valid) raylib_lite_asset_release(&fast->atlases[i].view);
        }
        free(fast);
        return NULL;
    }
    for (int i = 0; i < RF_ATLAS_COUNT; ++i) {
        if (!fast->atlases[i].valid ||
            !rf_register_atlas(fast, i, NULL, fast->atlases[i].frame_count)) {
            for (int j = 0; j < RF_ATLAS_COUNT; ++j) {
                if (fast->atlases[j].valid) raylib_lite_asset_release(&fast->atlases[j].view);
            }
            free(fast);
            return NULL;
        }
    }
    /* The 480/552 hero sprites carry an all-opaque alpha plane; detect once. */
    rf_mark_opaque(fast, &ctx->hero_src[APP_RENDER_HERO_480]);
    rf_mark_opaque(fast, &ctx->hero_src[APP_RENDER_HERO_552]);
    ctx->fast = fast;
    return fast;
}

bool render_fast_init(render_ctx_t *ctx)
{
    struct render_fast *fast = rf_open_fast(ctx);
    if (!fast) return false;
    const uint64_t init_t0 = rf_now_us();
    rf_bake_plates(ctx);
    const uint64_t sheen_t0 = rf_now_us();
    rf_build_sheen_tables(fast, ctx);
    fast->init_sheen_ms = rf_since_us(sheen_t0) / 1000U;
    fast->init_total_ms = rf_since_us(init_t0) / 1000U;
#if !defined(ESP_PLATFORM)
    if (getenv("FLOWER_FAST_DEBUG")) {
        rf_debug_memory(fast);
        fprintf(stderr, "RFDEBUG sheen pix=%u/%u steadyP=%u\n",
                fast->sheen_tables[0].pix_count, fast->sheen_tables[1].pix_count,
                fast->rest_prim_pixel_count);
    }
#endif
    return true;
}

#if defined(ESP_PLATFORM)
bool render_fast_init_early(render_ctx_t *ctx)
{
    struct render_fast *fast = rf_open_fast(ctx);
    if (!fast) return false;
    fast->init_start_us = rf_now_us();
    fast->rest_ready = rf_build_overlay_luts(ctx, fast, false);
    const uint64_t sheen_t0 = rf_now_us();
    rf_build_sheen_tables(fast, ctx);
    fast->init_sheen_ms = rf_since_us(sheen_t0) / 1000U;
    fast->init_early_ms = rf_since_us(fast->init_start_us) / 1000U;
    return true;
}

void render_fast_bake_late(render_ctx_t *ctx)
{
    struct render_fast *fast = ctx ? ctx->fast : NULL;
    if (!fast) return;
    /* Ambient is bake-only; build it here so its hot table does not spill the
     * early sheen/petal tables into slow RTC RAM. It is freed after rest bake. */
    rf_build_ambient_lut(ctx, fast);
    rf_bake_plates_rest(ctx);
    fast->init_total_ms = rf_since_us(fast->init_start_us) / 1000U;
}
#endif
