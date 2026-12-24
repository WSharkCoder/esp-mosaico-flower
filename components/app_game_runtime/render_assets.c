// SPDX-License-Identifier: Apache-2.0
/* Loads the baked MSA1 atlases (petal variants, bouquet hero, FX sprites) and
 * resolves every frame by FNV-1a id once at startup. No per-frame allocation. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "private/render_internal.h"
#if defined(ESP_PLATFORM)
#include "private/flower_device_assets.h"
#include "private/flower_device_prerender.h"
#include "private/flower_device_data.h"
#endif
#if defined(RAYLIB_LITE_HOST_SIMULATION) && !defined(RAYLIB_LITE_GAME_NATIVE)
#include "host_asset_runtime.h"
#endif

static uint32_t fnv1a(const char *name) {
    uint32_t value = 2166136261u;
    for (const unsigned char *p = (const unsigned char *)name; *p; ++p) {
        value = (value ^ (uint32_t)*p) * 16777619u;
    }
    return value;
}

static bool atlas_open(render_atlas_t *slot, const char *name) {
    memset(slot, 0, sizeof(*slot));
    raylib_lite_atlas_t atlas = raylib_lite_atlas_load(name);
    if (atlas.texture.id == 0 || atlas.frame_count == 0 || !atlas.descriptor) {
        return false;
    }
    slot->atlas = atlas;
    slot->loaded = true;
    return true;
}

static bool frame_of(const render_atlas_t *slot, const char *name, Rectangle *out) {
    raylib_lite_sprite_frame_t frame;
    if (raylib_lite_atlas_get_frame_copy(slot->atlas, fnv1a(name), &frame) != RAYLIB_LITE_OK) {
        return false;
    }
    if (frame.source.width <= 0.0f || frame.source.height <= 0.0f) {
        return false;
    }
    *out = frame.source;
    return true;
}

static bool load_petal_frames(const render_atlas_t *slot,
                              Rectangle out[2][APP_FX_PETAL_VARIANTS][APP_FX_PETAL_TIERS]) {
    for (int pv = 0; pv < APP_FX_PETAL_VARIANTS; ++pv) {
        for (int tier = 0; tier < APP_FX_PETAL_TIERS; ++tier) {
            for (int back = 0; back < 2; ++back) {
                char name[16];
                snprintf(name, sizeof(name), "%c%c%02dt%d", 'p', back ? 'b' : 'f', pv, tier);
                if (!frame_of(slot, name, &out[back][pv][tier])) {
                    return false;
                }
            }
        }
    }
    return true;
}

void render_assets_shutdown(render_ctx_t *ctx) {
    if (!ctx) {
        return;
    }
    render_fast_shutdown(ctx);
    if (ctx->petals.loaded) raylib_lite_atlas_unload(ctx->petals.atlas);
    if (ctx->mask.loaded) raylib_lite_atlas_unload(ctx->mask.atlas);
    if (ctx->hero.loaded) raylib_lite_atlas_unload(ctx->hero.atlas);
    if (ctx->fx.loaded) raylib_lite_atlas_unload(ctx->fx.atlas);
#if defined(ESP_PLATFORM)
    flower_device_prerender_shutdown();
    flower_device_assets_shutdown();
    flower_device_data_shutdown();
#endif
    memset(ctx, 0, sizeof(*ctx));
}

static bool render_assets_open_atlases(render_ctx_t *ctx) {
    if (!atlas_open(&ctx->petals, "petals.dat") ||
        !load_petal_frames(&ctx->petals, ctx->petal_src)) {
        render_assets_shutdown(ctx);
        return false;
    }
#ifdef RAYLIB_LITE_HOST_SIMULATION
    if (atlas_open(&ctx->mask, "petalmask.dat") &&
        load_petal_frames(&ctx->mask, ctx->mask_src)) {
        ctx->mask_available = true;
    } else {
        if (ctx->mask.loaded) raylib_lite_atlas_unload(ctx->mask.atlas);
        ctx->mask.loaded = false;
        ctx->mask_available = false;
    }
#endif

    static const char *const hero_names[APP_RENDER_HERO_FRAMES] = {
        "hero480", "hero552", "echo552", "glints480",
    };
    if (!atlas_open(&ctx->hero, "hero.dat")) {
        render_assets_shutdown(ctx);
        return false;
    }
    for (int i = 0; i < APP_RENDER_HERO_FRAMES; ++i) {
        if (!frame_of(&ctx->hero, hero_names[i], &ctx->hero_src[i])) {
            render_assets_shutdown(ctx);
            return false;
        }
    }

    static const char *const fx_fixed[APP_RENDER_FX_FRAME_COUNT] = {
        [APP_RENDER_FX_TABLE_LIGHT] = "table_light",
        [APP_RENDER_FX_AMBIENT] = "ambient",
        [APP_RENDER_FX_SOFT] = "soft",
        [APP_RENDER_FX_VIGNETTE] = "vignette",
        [APP_RENDER_FX_SCRIM] = "scrim",
        [APP_RENDER_FX_BLOOM] = "bloom",
        [APP_RENDER_FX_CH_CORE] = "ch_core",
        [APP_RENDER_FX_CH_HOT] = "ch_hot",
        [APP_RENDER_FX_CH_HALO] = "ch_halo",
        [APP_RENDER_FX_FIRE_CORE] = "fire_core",
        [APP_RENDER_FX_FIRE_HALO] = "fire_halo",
        [APP_RENDER_FX_SHEEN_BASE] = "sheen_base",
        [APP_RENDER_FX_SHEEN_THIN] = "sheen_thin",
        [APP_RENDER_FX_SHADOW] = "shadow",
        [APP_RENDER_FX_TEXT] = "text",
    };
    if (!atlas_open(&ctx->fx, "fx.dat")) {
        render_assets_shutdown(ctx);
        return false;
    }
    for (int i = 0; i < APP_RENDER_FX_FRAME_COUNT; ++i) {
        char name[24];
        if (fx_fixed[i]) {
            snprintf(name, sizeof(name), "%s", fx_fixed[i]);
        } else {
            int rel = i - APP_RENDER_FX_POP_BASE;
            int popper = rel / APP_RENDER_FX_POP_STRIDE;
            int item = rel % APP_RENDER_FX_POP_STRIDE;
            if (popper < 0 || popper >= APP_FX_POPPER_COUNT) {
                render_assets_shutdown(ctx);
                return false;
            }
            if (item == 0) {
                snprintf(name, sizeof(name), "pop%d", popper);
            } else if (item == 1) {
                snprintf(name, sizeof(name), "popsh%d", popper);
            } else {
                snprintf(name, sizeof(name), "glint%d_%d", popper, item - 2);
            }
        }
        if (!frame_of(&ctx->fx, name, &ctx->fx_src[i])) {
            render_assets_shutdown(ctx);
            return false;
        }
    }
    return true;
}

bool render_assets_init(render_ctx_t *ctx, const char *asset_root) {
    memset(ctx, 0, sizeof(*ctx));
#if defined(RAYLIB_LITE_HOST_SIMULATION) && !defined(RAYLIB_LITE_GAME_NATIVE)
    raylib_lite_host_assets_set_root(asset_root);
#else
    (void)asset_root; /* Native assets are registered by the Engine launcher. */
#endif
#if defined(ESP_PLATFORM)
    if (!flower_device_assets_prepare()) {
        return false;
    }
#endif
    if (!render_assets_open_atlases(ctx)) {
        return false;
    }
#if defined(RAYLIB_LITE_HOST_SIMULATION) && !defined(RAYLIB_LITE_GAME_NATIVE)
    /* Host late-rest consistency validation: allow the verification suite to
     * run the generic Engine renderer as the v11 equation reference. Device
     * builds never compile this branch and always install the fast path. */
    const char *disable_fast = getenv("FLOWER_DISABLE_FAST");
    if (disable_fast && disable_fast[0] == '1') {
        return true;
    }
#endif
    /* Device builds always install the fast renderer here; the slow
     * render_scene fallback is Host-verified only because device atlases crop
     * frames that only render_scene references. */
    if (!render_fast_init(ctx)) {
        render_assets_shutdown(ctx);
        return false;
    }
#if defined(ESP_PLATFORM)
    /* Prerendered frame source is optional: on any failure the live renderer
     * remains installed and exact. When ready, the show plate is redundant. */
    if (flower_device_prerender_init()) {
        render_fast_release_show_plate(ctx);
    }
#endif
    return true;
}

#if defined(ESP_PLATFORM)
bool render_assets_init_early(render_ctx_t *ctx, const char *asset_root) {
    (void)asset_root; /* Native assets are registered by the Engine launcher. */
    memset(ctx, 0, sizeof(*ctx));
    if (!flower_device_assets_prepare()) {
        return false;
    }
    if (!render_assets_open_atlases(ctx)) {
        return false;
    }
    /* Device early init builds every internal-SRAM table (overlay LUTs,
     * sheen, prerender engine and later sway petal tables) before the first
     * frame's engine activity so none of them spill into slow RTC RAM. */
    if (!render_fast_init_early(ctx)) {
        render_assets_shutdown(ctx);
        return false;
    }
    /* Prerendered frame source is optional: on any failure the live renderer
     * remains installed and exact. The show plate stays until the late bake,
     * whose completion releases it once prerender readiness is confirmed. */
    (void)flower_device_prerender_init();
    return true;
}

bool render_assets_bake_late(render_ctx_t *ctx) {
    if (!ctx || !ctx->fast) {
        return false;
    }
    render_fast_bake_late(ctx);
    /* Prerendered frame source is optional: on any failure the live renderer
     * remains installed and exact. When ready, the prerecorded frames make
     * the show plate redundant; otherwise the late-baked show plate stays. */
    if (flower_device_prerender_init()) {
        render_fast_release_show_plate(ctx);
    }
    return true;
}
#endif
