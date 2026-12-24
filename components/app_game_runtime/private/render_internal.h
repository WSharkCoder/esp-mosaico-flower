// SPDX-License-Identifier: Apache-2.0
/* Private renderer contract for app_game_runtime. Owns the Engine atlases and
 * per-frame scratch buffers used by the Host and device renderer. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "raylib_lite_raylib.h"
#include "raylib_lite_2d.h"

/* Engine Host compiles a flat source list with no component include paths;
 * firmware also resolves this relative path. Only the public model header and
 * the runtime's own generated data cross these translation units. */
#include "../../app_game/include/app_game.h"
#include "../generated/fx_rose33_data.h"
#include "fx_data.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    APP_RENDER_W = 480,
    APP_RENDER_H = 480,
#if defined(ESP_PLATFORM)
    APP_RENDER_MAX_PETALS = 500,
    APP_RENDER_MAX_CONFETTI = 300,
#else
    APP_RENDER_MAX_PETALS = 1057,
    APP_RENDER_MAX_CONFETTI = 600,
#endif
    APP_RENDER_MAX_SWAY_PETALS = 4,
    APP_RENDER_MAX_SWAY_SEGMENTS = 8,
    APP_RENDER_HERO_480 = 0,
    APP_RENDER_HERO_552 = 1,
    APP_RENDER_HERO_ECHO = 2,
    APP_RENDER_HERO_GLINTS = 3,
    APP_RENDER_HERO_FRAMES = 4,
    APP_RENDER_FX_TABLE_LIGHT = 0,
    APP_RENDER_FX_AMBIENT = 1,
    APP_RENDER_FX_SOFT = 2,
    APP_RENDER_FX_VIGNETTE = 3,
    APP_RENDER_FX_SCRIM = 4,
    APP_RENDER_FX_BLOOM = 5,
    APP_RENDER_FX_CH_CORE = 6,
    APP_RENDER_FX_CH_HOT = 7,
    APP_RENDER_FX_CH_HALO = 8,
    APP_RENDER_FX_FIRE_CORE = 9,
    APP_RENDER_FX_FIRE_HALO = 10,
    APP_RENDER_FX_POP_BASE = 11,
    APP_RENDER_FX_POP_STRIDE = 14, /* pop sprite, shadow, 12 glint stages */
    APP_RENDER_FX_SHEEN_BASE = 67,
    APP_RENDER_FX_SHEEN_THIN = 68,
    APP_RENDER_FX_SHADOW = 69,
    APP_RENDER_FX_TEXT = 70,
    APP_RENDER_FX_FRAME_COUNT = 71,
};

#define APP_RENDER_FX_POP(i) (APP_RENDER_FX_POP_BASE + (int)(i) * APP_RENDER_FX_POP_STRIDE)
#define APP_RENDER_FX_POPSH(i) (APP_RENDER_FX_POP(i) + 1)
#define APP_RENDER_FX_GLINT(i, stage) (APP_RENDER_FX_POP(i) + 2 + (int)(stage))

/* Rendering only for a 480x480 viewport; returns 0 when all frames resolved. */
#define APP_RENDER_COVERAGE_ACTION 100

typedef struct {
    raylib_lite_atlas_t atlas;
    bool loaded;
} render_atlas_t;

struct render_fast;

typedef struct render_ctx {
    render_atlas_t petals;
    render_atlas_t mask; /* Host verification only (white RGB petal silhouettes). */
    render_atlas_t hero;
    render_atlas_t fx;
    bool mask_available;

    Rectangle petal_src[2][APP_FX_PETAL_VARIANTS][APP_FX_PETAL_TIERS];
    Rectangle mask_src[2][APP_FX_PETAL_VARIANTS][APP_FX_PETAL_TIERS];
    Rectangle hero_src[APP_RENDER_HERO_FRAMES];
    Rectangle fx_src[APP_RENDER_FX_FRAME_COUNT];

    /* Host coverage verification: draw only the burst particle layer in white
     * on black so framebuffer luminance equals accumulated layer opacity. */
    bool coverage_mode;
    int cam_x;
    int cam_y;

    /* Per-frame scratch; never allocated after render_assets_init. */
    app_particle_draw_t pstate[APP_RENDER_MAX_PETALS];
    float pkey[APP_RENDER_MAX_PETALS];
    uint16_t porder[APP_RENDER_MAX_PETALS];
    uint16_t ptmp[APP_RENDER_MAX_PETALS];
    app_particle_draw_t cstate[APP_RENDER_MAX_CONFETTI];
    float ckey[APP_RENDER_MAX_CONFETTI];
    uint16_t corder[APP_RENDER_MAX_CONFETTI];
    uint16_t ctmp[APP_RENDER_MAX_CONFETTI];
    app_sway_segment_t segments[APP_RENDER_MAX_SWAY_SEGMENTS];

    struct render_fast *fast; /* optional fast compositor (render_fast.c) */
} render_ctx_t;

#include "render_fast.h"

/* Atlas ownership (render_assets.c). */
bool render_assets_init(render_ctx_t *ctx, const char *asset_root);
#if defined(ESP_PLATFORM)
/* Device split init: early opens atlases and builds internal-SRAM fast tables
 * before the first frame; late bakes the PSRAM-only plates on first update. */
bool render_assets_init_early(render_ctx_t *ctx, const char *asset_root);
bool render_assets_bake_late(render_ctx_t *ctx);
#endif
void render_assets_shutdown(render_ctx_t *ctx);

/* Frame composition (render_scene.c). */
void render_draw_frame(render_ctx_t *ctx, app_game_handle_t game,
                       const app_game_snapshot_t *snap);
/* Burst layer shared with coverage verification. With stage=false/shadows=false
 * it matches tools/design/anim/cov.py's measured layer. */
void render_draw_burst_layer(render_ctx_t *ctx, app_game_handle_t game,
                             const app_game_snapshot_t *snap, bool shadows, bool stage);

/* Low-level drawing helpers (render_scene.c); all honour ctx->cam_x/cam_y. */
uint8_t r_a8(float alpha);
Color r_color(uint8_t r, uint8_t g, uint8_t b, uint8_t a);
void r_blit_topleft(render_ctx_t *ctx, Texture2D tex, Rectangle src, int x, int y,
                    int w, int h, bool flip, Color tint);
void r_blit_center(render_ctx_t *ctx, Texture2D tex, Rectangle src, float cx, float cy,
                   int w, int h, bool flip, float rot_design, Color tint);
void r_draw_fullscreen(render_ctx_t *ctx, Texture2D tex, Rectangle src, float alpha);
void r_fill_screen(render_ctx_t *ctx, Color color);
void r_fill_rect(render_ctx_t *ctx, int x, int y, int w, int h, uint8_t r, uint8_t g,
                 uint8_t b, float alpha);
void r_ellipse_fill(render_ctx_t *ctx, float cx, float cy, float rx, float ry, uint8_t r,
                    uint8_t g, uint8_t b, float alpha);
void r_ellipse_outline(render_ctx_t *ctx, int cx, int cy, float radius, uint8_t r,
                       uint8_t g, uint8_t b, float alpha);
void r_line_1px(render_ctx_t *ctx, int x0, int y0, int x1, int y1, uint8_t r, uint8_t g,
                uint8_t b, float alpha);
void r_fill_quad(render_ctx_t *ctx, float x0, float y0, float x1, float y1, float x2,
                 float y2, float x3, float y3, uint8_t r, uint8_t g, uint8_t b, float a);

/* Particle drawing (render_burst.c). */
void render_draw_petal(render_ctx_t *ctx, uint8_t pv, float width, float cx, float cy,
                       float rot_design, bool flip, bool back, float squash, float alpha,
                       const uint8_t tint[3]);
void render_draw_petal_fx(render_ctx_t *ctx, const app_particle_draw_t *st, float width,
                          float alpha);
void render_draw_sway_petals(render_ctx_t *ctx, app_game_handle_t game, float t,
                             uint32_t seg_count);

#ifdef __cplusplus
}
#endif
