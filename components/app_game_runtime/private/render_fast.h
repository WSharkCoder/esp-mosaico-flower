// SPDX-License-Identifier: Apache-2.0
/* Fast software compositor for the v11 flower effect. Replicates Engine's
 * texture/primitive pixel math bit-exactly while clipping rotated blits to
 * tight oriented row spans and avoiding per-pixel divisions. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

struct render_fast;

typedef struct {
    uint32_t draws;         /* fast blits + fast fills + engine primitive calls */
    uint32_t scanned_px;    /* texture pixels visited after bbox/OBB clipping */
    uint32_t opaque_px;     /* direct writes (opaque texture/fill/plate/clear) */
    uint32_t blend_px;      /* destination read-modify-write pixels */
    uint32_t fullscreen_ops;/* ops whose clipped bbox covers the 480x480 target */
    uint32_t fullscreen_px; /* pixels written by those fullscreen ops */
    uint32_t fallback;      /* engine calls not handled by the fast path */
    uint32_t plates;        /* precomposed plate copies used this frame */
    /* Round-2 instrumentation (microseconds, except counts). */
    uint32_t prerender;     /* frames supplied by the prerecorded frame source */
    uint32_t decode_us;     /* time spent in the frame-source provider (JPEG) */
    uint32_t copy_us;       /* plate copies into the framebuffer */
    uint32_t level_us;      /* rest ambient-level delta application */
    uint32_t tick_us;       /* early-rest tick bitmap/delta application */
    uint32_t sheen_us;      /* rest-pass sheen bands (overlay state machine) */
    uint32_t finish_us;     /* rest finish: merged sheen + glints/vignette */
    uint32_t prim_us;       /* steady-rest compact confetti primitive pass */
    uint32_t clear_us;      /* render_fast_clear full-screen fill */
    /* Round-4 post-flow paths. */
    uint32_t confetti_us;   /* sway/steady confetti + petals primitive pass */
    uint32_t pose_us;       /* sway hero pose kernel (identity or rotated) */
    uint32_t overlay_us;    /* sway soft/glints/vignette overlay passes */
    uint32_t scrim_us;      /* tap scrim full-screen overlay */
    uint32_t tap_us;        /* tap ripples/hairlines/text + tap state finish */
    uint32_t vig_us;        /* standalone vignette pass */
    uint32_t dark_us;       /* fade-to-black overlay */
    /* Round-5b finish split (all included in finish_us). */
    uint32_t finish_prep_us;  /* glint/vig/sheen state table preparation */
    uint32_t finish_merge_us; /* merged span/run/tick sheen+vignette loop */
    uint32_t finish_prim_us;  /* primitive tail apply inside rest finish */
    uint32_t sway_fuse_us;    /* fused sway glints+sheen+vignette pass */
    uint32_t sway_plain_us;   /* fused sway plain row segments */
    uint32_t sway_sheen_us;   /* fused sway sheen row segments */
    uint32_t sway_glint_zero; /* per-frame glint pixels with id 0 */
    uint32_t sway_glint_tab;  /* per-frame glint pixels blended via table */
    uint32_t sway_glint_rare; /* per-frame glint pixels blended via rare */
    uint32_t sway_glint_noop; /* per-frame table states skipped as identity */
    uint32_t sway_main_us;    /* fused sway rows on the main/core-1 task */
    uint32_t sway_helper_us;  /* core-0 helper rows (+ msync when enabled) */
    uint32_t sway_wait_us;    /* main task waiting for the helper */
    uint32_t sway_msync_us;   /* helper cache writeback time (0 when skipped) */
} render_fast_stats_t;

typedef struct {
    bool rest_ready;
    bool sway_ready;
    bool post_ready;
    bool steady_ready;
    bool sway_helper; /* device core-0 helper enabled (0 if unavailable/failed) */
    uint32_t rest_ms;
    uint32_t sway_ms;
    uint32_t post_ms;
    uint32_t show_ms;
    uint32_t sheen_ms;
    uint32_t total_ms;
    uint16_t glint_states;
    uint16_t vig_states;
    uint16_t soft_states;
    uint16_t scrim_states;
    /* Boot bake memory diagnostics: phases post(0)/rest(1)/sway(2)/show(3). */
    uint32_t bake_free_before[4];
    uint32_t bake_largest_before[4];
    uint32_t bake_free_after[4];
    uint32_t bake_largest_after[4];
    uint8_t post_alloc_mode; /* 0 failed, 1 contiguous, 2 separate */
    uint8_t post_fail_stage; /* 0 none, 1 p1, 2 p2, 3 p3, 4 p4, 5 contiguous */
} render_fast_diag_t;

bool render_fast_init(render_ctx_t *ctx);
#if defined(ESP_PLATFORM)
/* Device split init: build internal-SRAM overlay/sheen tables before the
 * first frame, then bake PSRAM-only plates after first present on first
 * update. Host keeps the single full render_fast_init path above. */
bool render_fast_init_early(render_ctx_t *ctx);
void render_fast_bake_late(render_ctx_t *ctx);
#endif
void render_fast_shutdown(render_ctx_t *ctx);
void render_fast_get_diag(const render_ctx_t *ctx, render_fast_diag_t *out);
void render_fast_begin_frame(render_ctx_t *ctx);
bool render_fast_active(const render_ctx_t *ctx);
bool render_fast_blit(render_ctx_t *ctx, Texture2D tex, Rectangle src, bool flip_x,
                      bool flip_y, Rectangle dest, Vector2 origin, float rotation,
                      Color tint);
bool render_fast_fill_rect(render_ctx_t *ctx, int x, int y, int w, int h, Color color);
bool render_fast_triangle(render_ctx_t *ctx, int ax, int ay, int bx, int by, int cx, int cy,
                          Color color);
bool render_fast_ellipse(render_ctx_t *ctx, int cx, int cy, float rx, float ry, Color color,
                         bool outline);
bool render_fast_line(render_ctx_t *ctx, int x0, int y0, int x1, int y1, Color color);
void render_fast_clear(render_ctx_t *ctx, Color color);
void render_fast_note_fallback(render_ctx_t *ctx);
bool render_fast_bake_active(const render_ctx_t *ctx);
void render_fast_get_stats(const render_ctx_t *ctx, render_fast_stats_t *out);

/* Precomposed plates (built once during render_fast_init). */
bool render_fast_copy_show_plate(render_ctx_t *ctx);
/* Device-only memory trim: once the prerecorded frame source covers the show
 * segment, release the show plate so PSRAM stays above the required margin. */
void render_fast_release_show_plate(render_ctx_t *ctx);
bool render_fast_take_table_light(render_ctx_t *ctx);
int render_fast_rest_plate_index(const render_ctx_t *ctx, uint8_t ambient_a8);
bool render_fast_rest_path_available(const render_ctx_t *ctx, int tick_rel, float t);
bool render_fast_copy_rest_plate(render_ctx_t *ctx, int index, int tick_rel,
                                 bool *skip_primitives);
bool render_fast_copy_rest_tap_plate(render_ctx_t *ctx, int index, int tick_rel,
                                     uint8_t glint_a8);
void render_fast_rest_finish(render_ctx_t *ctx);
bool render_fast_rest_steady_confetti(render_ctx_t *ctx, float t, bool front);
bool render_fast_sway_ready_available(const render_ctx_t *ctx);
bool render_fast_copy_sway_ready_plate(render_ctx_t *ctx, uint8_t ambient_a8);
bool render_fast_copy_sway_ready_mid_plate(render_ctx_t *ctx, uint8_t ambient_a8);
bool render_fast_copy_sway_ready_tap_plate(render_ctx_t *ctx, uint8_t ambient_a8);
bool render_fast_post_sway_available(const render_ctx_t *ctx);
bool render_fast_copy_post_sway_plate(render_ctx_t *ctx, uint8_t glint_a8, bool mid_only);
void render_fast_finish_sheen_plain(render_ctx_t *ctx);
bool render_fast_tap_flush(render_ctx_t *ctx, uint8_t scrim_ta);
bool render_fast_draw_vignette_dark(render_ctx_t *ctx, uint8_t dark_ta);
bool render_fast_sheen_blit(render_ctx_t *ctx, Texture2D tex, Rectangle src, bool flip_x,
                            bool flip_y, Rectangle dest, Vector2 origin, float rotation,
                            Color tint);
bool render_fast_sway_base(render_ctx_t *ctx, float cx, float cy, float size, float rot,
                           uint8_t soft_a8);
void render_fast_prepare_sway_petals(render_ctx_t *ctx, app_game_handle_t game);
bool render_fast_sway_overlay_available(const render_ctx_t *ctx);
void render_fast_sway_sheen_begin(render_ctx_t *ctx);
bool render_fast_sway_overlay_finish(render_ctx_t *ctx, uint8_t glint_ta,
                                     uint8_t vig_ta);
void render_fast_sway_petal_begin(render_ctx_t *ctx);
bool render_fast_sway_petal_end(render_ctx_t *ctx);
void render_fast_sway_full_abort(render_ctx_t *ctx);
bool render_fast_sway_full_finish(render_ctx_t *ctx, float cx, float cy,
                                  float size, float rot, uint8_t soft_a8,
                                  uint8_t glint_ta, uint8_t vig_ta);
void render_fast_tap_begin(render_ctx_t *ctx);
void render_fast_tap_end(render_ctx_t *ctx);
void render_fast_confetti_begin(render_ctx_t *ctx);
void render_fast_confetti_end(render_ctx_t *ctx);
void render_fast_set_prim_back(render_ctx_t *ctx, bool back);
void render_fast_note_pre_petals(render_ctx_t *ctx);
void render_fast_set_suppress(render_ctx_t *ctx, bool suppress);
bool render_fast_blit_suppressed(const render_ctx_t *ctx);

/* Optional prerecorded frame source seam (show..reveal). */
bool render_fast_get_frame_target(render_ctx_t *ctx, uint16_t **pixels,
                                  size_t *stride_px);
void render_fast_note_prerender(render_ctx_t *ctx);
void render_fast_note_prerender_ex(render_ctx_t *ctx, uint32_t decode_us);

/* Device bench microbenchmark hooks: redirect the fast compositor to a scratch
 * target without disturbing persistent rest state, and compute the CPU
 * expected value of one sampled texture-blend pixel. */
bool render_fast_probe_begin(render_ctx_t *ctx, uint16_t *target, int width, int height,
                             size_t stride);
void render_fast_probe_end(render_ctx_t *ctx);
bool render_fast_probe_expected(render_ctx_t *ctx, Texture2D tex, Rectangle src,
                                Rectangle dest, Vector2 origin, float rotation,
                                uint8_t tint_a, uint16_t bg, int x, int y,
                                uint16_t *expected, uint8_t *raw_a, uint16_t *src_px);

/* Probe v3: run the production paired span/run/tick merge kernels on real
 * sheen span programs plus vignette/primitive/tick state, verify bit-exact
 * against the generic stream merge path, and time the new kernel. */
typedef struct {
    uint32_t iters;
    uint32_t avg_us;
    uint32_t min_us;
    uint32_t max_us;
    uint64_t sum_us;
    uint32_t mismatches;
    uint32_t max_err;
    uint32_t pixels;
    uint32_t aux0;
    uint32_t aux1;
    bool ok;
} render_fast_probe_merge_result_t;

bool render_fast_probe_rest_merge_v2(render_ctx_t *ctx, uint16_t *target, int mode,
                                     uint32_t iters,
                                     render_fast_probe_merge_result_t *out);
bool render_fast_probe_sway_fuse(render_ctx_t *ctx, uint16_t *target, uint32_t iters,
                                 render_fast_probe_merge_result_t *out);
bool render_fast_probe_sway_ablate(render_ctx_t *ctx, uint16_t *target, int level,
                                   uint32_t iters,
                                   render_fast_probe_merge_result_t *out);
bool render_fast_probe_sway_petal(render_ctx_t *ctx, uint16_t *target, uint32_t iters,
                                  render_fast_probe_merge_result_t *out);
bool render_fast_probe_glint_rare(render_ctx_t *ctx, uint16_t *target, uint32_t iters,
                                  render_fast_probe_merge_result_t *out);

#if defined(ESP_PLATFORM)
/* Device bench hook: update core-0 sway helper priority, row split and glint
 * table cap at runtime (main [0, split), helper [split, 480)); split or cap
 * changes rerun the deterministic helper self-check on the next band. The
 * default cap is 768 (range 128..768); ids above the cap use the exact dense
 * rare path while the built table stays intact. */
void render_fast_sway_helper_config(int prio, int split, int gcap);

/* Device-only PPA partial-copy gate: probe tests the production helper on
 * several target alignments; live copies use PPA only after all pass. */
bool render_fast_ppa_partial_copy_probe(render_ctx_t *ctx, void *client,
                                        uint16_t *fb, const uint16_t *plate);
bool render_fast_ppa_partial_copy_probe_h(render_ctx_t *ctx, void *client,
                                          uint16_t *fb, const uint16_t *plate,
                                          int height);
void render_fast_ppa_partial_set(render_ctx_t *ctx, bool ok, uint32_t rem_mask);
#endif
