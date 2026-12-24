// SPDX-License-Identifier: Apache-2.0
/* Scene composition and low-level drawing helpers for the v11 flower effect.
 * Mirrors tools/design/anim/render.py draw order with Engine 2D primitives.
 * Trig-free math helper names are local to the runtime.
 * Device builds always install the fast renderer (and the prerecorded frame
 * source when ready) in render_assets_init; the slow render_scene fallback is
 * kept for Host verification. Device atlases crop hero/fx frames to the fast
 * subset, so frames referenced only here (echo552, popper/confetti/glint
 * sprites, bloom, ...) resolve to the transparent 1x1 placeholder if this path
 * is ever reached on device. */
#include <math.h>
#include <string.h>
#include "private/render_internal.h"
#include "private/render_prerender.h"

#define R_PI 3.14159265358979323846f
#define R_TWO_PI 6.28318530717958647692f

static inline float r_clamp01(float x) {
    if (x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

static inline float r_smooth(float x) {
    x = r_clamp01(x);
    return x * x * (3.0f - 2.0f * x);
}

static inline float r_lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

static inline float r_gauss(float x) {
    return expf(-(x * x));
}

uint8_t r_a8(float alpha) {
    if (!(alpha > 0.0f)) return 0;
    if (alpha >= 1.0f) return 255;
    return (uint8_t)(alpha * 255.0f + 0.5f);
}

Color r_color(uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    Color c;
    c.r = r;
    c.g = g;
    c.b = b;
    c.a = a;
    return c;
}

void r_blit_topleft(render_ctx_t *ctx, Texture2D tex, Rectangle src, int x, int y, int w,
                    int h, bool flip, Color tint) {
    if (tint.a == 0 || w <= 0 || h <= 0) return;
    Rectangle dest = {(float)(x + ctx->cam_x), (float)(y + ctx->cam_y), (float)w, (float)h};
    if (render_fast_blit(ctx, tex, src, flip, false, dest, (Vector2){0.0f, 0.0f}, 0.0f,
                         tint)) {
        return;
    }
    Rectangle s = src;
    /* Engine mirroring convention: negate the source width, keep source.x. */
    if (flip) s.width = -s.width;
    raylib_lite_2d_draw_texture_pro(tex, s, dest, (Vector2){0.0f, 0.0f}, 0.0f, tint);
}

/* Python round(): round-half-to-even (design renderer paste offsets). */
static int r_py_round(double v) {
    double f = floor(v);
    double diff = v - f;
    if (diff > 0.5) return (int)(f + 1.0);
    if (diff < 0.5) return (int)f;
    int fi = (int)f;
    return (fi & 1) ? fi + 1 : fi;
}

/* Pillow Image.rotate(expand=True) output bounds: rotate the four sprite corners
 * about the sprite centre and take ceil/floor extents. Used to place rotated
 * sprites on the same pixel lattice as reference paste(round(cx - nw/2)). */
static void r_pil_rot_bounds(int w, int h, double rot_design, int *nw, int *nh) {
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

void r_blit_center(render_ctx_t *ctx, Texture2D tex, Rectangle src, float cx, float cy,
                   int w, int h, bool flip, float rot_design, Color tint) {
    if (tint.a == 0 || w <= 0 || h <= 0) return;
    Rectangle s = src;
    if (flip) s.width = -s.width;
    double x = (double)cx + (double)ctx->cam_x;
    double y = (double)cy + (double)ctx->cam_y;
    if (fabsf(rot_design) < 0.05f) {
        int left = r_py_round(x - (double)w * 0.5);
        int top = r_py_round(y - (double)h * 0.5);
        Rectangle dest = {(float)left, (float)top, (float)w, (float)h};
        if (render_fast_blit(ctx, tex, src, flip, false, dest, (Vector2){0.0f, 0.0f},
                             0.0f, tint)) {
            return;
        }
        raylib_lite_2d_draw_texture_pro(tex, s, dest, (Vector2){0.0f, 0.0f}, 0.0f, tint);
    } else {
        /* Engine rotation is clockwise on a y-down screen; design rotations are
         * PIL counter-clockwise degrees, hence the negated angle. Place the
         * destination centre so the expanded-rotation pixel lattice matches
         * Pillow rotate(expand=True) followed by paste at the rounded corner. */
        int nw = w, nh = h;
        r_pil_rot_bounds(w, h, (double)rot_design, &nw, &nh);
        double dx = r_py_round(x - (double)nw * 0.5);
        double dy = r_py_round(y - (double)nh * 0.5);
        Rectangle dest = {(float)(dx + (double)nw * 0.5), (float)(dy + (double)nh * 0.5),
                          (float)w, (float)h};
        Vector2 origin = {(float)w * 0.5f, (float)h * 0.5f};
        if (render_fast_sheen_blit(ctx, tex, src, flip, false, dest, origin, -rot_design,
                                   tint)) {
            return;
        }
        if (render_fast_blit(ctx, tex, src, flip, false, dest, origin, -rot_design, tint)) {
            return;
        }
        raylib_lite_2d_draw_texture_pro(tex, s, dest, origin, -rot_design, tint);
    }
}

void r_draw_fullscreen(render_ctx_t *ctx, Texture2D tex, Rectangle src, float alpha) {
    uint8_t a = r_a8(alpha);
    if (!a) return;
    r_blit_topleft(ctx, tex, src, 0, 0, APP_RENDER_W, APP_RENDER_H, false,
                   r_color(255, 255, 255, a));
}

void r_fill_rect(render_ctx_t *ctx, int x, int y, int w, int h, uint8_t r, uint8_t g,
                 uint8_t b, float alpha) {
    uint8_t a = r_a8(alpha);
    if (!a || w <= 0 || h <= 0) return;
    Color c = r_color(r, g, b, a);
    if (render_fast_fill_rect(ctx, x + ctx->cam_x, y + ctx->cam_y, w, h, c)) return;
    raylib_lite_raylib_draw_rectangle(x + ctx->cam_x, y + ctx->cam_y, w, h, c);
}

void r_fill_screen(render_ctx_t *ctx, Color color) {
    if (render_fast_fill_rect(ctx, ctx->cam_x, ctx->cam_y, APP_RENDER_W, APP_RENDER_H,
                              color)) {
        return;
    }
    raylib_lite_raylib_draw_rectangle(ctx->cam_x, ctx->cam_y, APP_RENDER_W, APP_RENDER_H,
                                      color);
}

void r_ellipse_fill(render_ctx_t *ctx, float cx, float cy, float rx, float ry, uint8_t r,
                    uint8_t g, uint8_t b, float alpha) {
    uint8_t a = r_a8(alpha);
    if (!a || render_fast_bake_active(ctx)) return;
    int x = (int)lroundf(cx) + ctx->cam_x;
    int y = (int)lroundf(cy) + ctx->cam_y;
    Color c = r_color(r, g, b, a);
    if (render_fast_ellipse(ctx, x, y, rx, ry, c, false)) return;
    render_fast_note_fallback(ctx);
    raylib_lite_raylib_draw_ellipse(x, y, rx, ry, c);
}

void r_ellipse_outline(render_ctx_t *ctx, int cx, int cy, float radius, uint8_t r,
                       uint8_t g, uint8_t b, float alpha) {
    uint8_t a = r_a8(alpha);
    if (!a || render_fast_bake_active(ctx)) return;
    Color c = r_color(r, g, b, a);
    int x = cx + ctx->cam_x;
    int y = cy + ctx->cam_y;
    /* 2 px ring: Engine outlines are 1 px, so trace two nested radii. */
    if (render_fast_ellipse(ctx, x, y, radius, radius, c, true)) {
        if (radius - 1.0f >= 0.5f) {
            render_fast_ellipse(ctx, x, y, radius - 1.0f, radius - 1.0f, c, true);
        }
        return;
    }
    render_fast_note_fallback(ctx);
    if (radius >= 0.5f) raylib_lite_raylib_draw_ellipse_lines(x, y, radius, radius, c);
    if (radius - 1.0f >= 0.5f) {
        raylib_lite_raylib_draw_ellipse_lines(x, y, radius - 1.0f, radius - 1.0f, c);
    }
}

void r_line_1px(render_ctx_t *ctx, int x0, int y0, int x1, int y1, uint8_t r, uint8_t g,
                uint8_t b, float alpha) {
    uint8_t a = r_a8(alpha);
    if (!a || render_fast_bake_active(ctx)) return;
    int ax = x0 + ctx->cam_x, ay = y0 + ctx->cam_y;
    int bx = x1 + ctx->cam_x, by = y1 + ctx->cam_y;
    Color c = r_color(r, g, b, a);
    if (render_fast_line(ctx, ax, ay, bx, by, c)) return;
    render_fast_note_fallback(ctx);
    raylib_lite_raylib_draw_line(ax, ay, bx, by, c);
}

void r_fill_quad(render_ctx_t *ctx, float x0, float y0, float x1, float y1, float x2,
                 float y2, float x3, float y3, uint8_t r, uint8_t g, uint8_t b, float a) {
    uint8_t ai = r_a8(a);
    if (!ai || render_fast_bake_active(ctx)) return;
    Color c = r_color(r, g, b, ai);
    int ix0 = (int)lroundf(x0) + ctx->cam_x, iy0 = (int)lroundf(y0) + ctx->cam_y;
    int ix1 = (int)lroundf(x1) + ctx->cam_x, iy1 = (int)lroundf(y1) + ctx->cam_y;
    int ix2 = (int)lroundf(x2) + ctx->cam_x, iy2 = (int)lroundf(y2) + ctx->cam_y;
    int ix3 = (int)lroundf(x3) + ctx->cam_x, iy3 = (int)lroundf(y3) + ctx->cam_y;
    if (render_fast_triangle(ctx, ix0, iy0, ix1, iy1, ix2, iy2, c)) {
        render_fast_triangle(ctx, ix0, iy0, ix2, iy2, ix3, iy3, c);
        return;
    }
    render_fast_note_fallback(ctx);
    Vector2 p0 = {(float)ix0, (float)iy0};
    Vector2 p1 = {(float)ix1, (float)iy1};
    Vector2 p2 = {(float)ix2, (float)iy2};
    Vector2 p3 = {(float)ix3, (float)iy3};
    raylib_lite_raylib_draw_triangle(p0, p1, p2, c);
    raylib_lite_raylib_draw_triangle(p0, p2, p3, c);
}

static void camera_impulse(float t, float t0, float amp, float tau, float fx, float fy,
                           float *dx, float *dy) {
    float u = t - t0;
    if (u < 0.0f || u >= 0.55f) return;
    float env = expf(-u / tau);
    *dx += amp * env * cosf(R_TWO_PI * u / fx);
    *dy += amp * 0.55f * env * sinf(R_TWO_PI * u / fy + 0.8f);
}

static void compute_camera(const app_flower_timeline_t *tl, const app_game_snapshot_t *snap,
                           float t, int *cx, int *cy) {
    float dx = 0.0f, dy = 0.0f;
    camera_impulse(t, tl->fire, 9.0f, 0.15f, 0.11f, 0.13f, &dx, &dy);
    if (snap->has_shake2) {
        camera_impulse(t, snap->t_shake2, 6.5f, 0.12f, 0.10f, 0.12f, &dx, &dy);
    }
    if (fabsf(dx) > 0.05f || fabsf(dy) > 0.05f) {
        *cx = (int)lroundf(dx);
        *cy = (int)lroundf(dy);
    } else {
        *cx = 0;
        *cy = 0;
    }
}

static void draw_hero_pose(render_ctx_t *ctx, float cx, float cy, float size, float rot) {
    int k = (int)lroundf(size);
    if (k < 2) k = 2;
    int frame = k <= 516 ? APP_RENDER_HERO_480 : APP_RENDER_HERO_552;
    r_blit_center(ctx, ctx->hero.atlas.texture, ctx->hero_src[frame], cx, cy, k, k, false,
                  rot, r_color(255, 255, 255, 255));
}

static void draw_echo_pair(render_ctx_t *ctx, app_game_handle_t game, float t) {
    static const float dtg[2] = {0.06f, 0.12f};
    static const float am[2] = {0.62f, 0.36f};
    for (int i = 0; i < 2; ++i) {
        app_sway_eval_t e;
        app_game_eval_sway_at(game, t - dtg[i], &e);
        if (!e.has_sway) continue;
        int k = (int)lroundf(e.pose_size);
        if (k < 2) k = 2;
        r_blit_center(ctx, ctx->hero.atlas.texture, ctx->hero_src[APP_RENDER_HERO_ECHO],
                      e.pose_cx, e.pose_cy, k, k, false, e.pose_rot,
                      r_color(255, 255, 255, r_a8(am[i])));
    }
}

static void draw_sheen(render_ctx_t *ctx, const app_game_snapshot_t *snap,
                       const app_flower_timeline_t *tl, float t, float strength) {
    if (strength <= 0.004f) return;
    float ts = t;
    if (snap->has_tap) {
        float freeze = snap->t_tap + tl->sheen_freeze_off;
        float text_fade = snap->t_tap + tl->text_fade_off;
        if (t >= freeze && t < text_fade) {
            ts = freeze;
        } else if (t >= text_fade) {
            ts = freeze + (t - text_fade);
        }
    }
    float prog = fmodf(ts * 0.16f, 1.0f);
    if (prog < 0.0f) prog += 1.0f;
    float cx = -140.0f + prog * 760.0f;
    float cy = 240.0f + (cx - 240.0f) * -0.12f;
    r_blit_center(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_SHEEN_BASE], cx, cy,
                  760, 46, false, -34.0f, r_color(255, 255, 255, r_a8(strength * 0.92f)));
    float prog2 = fmodf(ts * 0.16f + 0.45f, 1.0f);
    if (prog2 < 0.0f) prog2 += 1.0f;
    float cx2 = -100.0f + prog2 * 680.0f;
    r_blit_center(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_SHEEN_THIN], cx2,
                  cy + 18.0f, 700, 14, false, -34.0f,
                  r_color(255, 255, 255, r_a8(strength * 0.62f)));
}

static void draw_tap(render_ctx_t *ctx, const app_game_snapshot_t *snap,
                     const app_flower_timeline_t *tl, float t) {
    if (!snap->has_tap) return;
    float t_tap = snap->t_tap;
    if (t < t_tap - 0.02f) return;
    float k_in = r_smooth((t - t_tap - 0.04f) / 0.34f);
    float k_out = r_smooth((t - (t_tap + tl->text_fade_off)) / 0.26f);
    float sc = k_in * (1.0f - k_out);
    const uint8_t scrim_ta = sc > 0.004f ? r_a8(sc) : 0u;
    if (!render_fast_tap_flush(ctx, scrim_ta) && scrim_ta) {
        r_draw_fullscreen(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_SCRIM], sc);
    }
    float age = t - t_tap;
    if (age >= 0.0f && age <= 0.5f) {
        static const float ripple_t0[2] = {0.0f, 0.10f};
        static const float ripple_rmax[2] = {54.0f, 40.0f};
        static const float ripple_a0[2] = {0.5f, 0.32f};
        for (int i = 0; i < 2; ++i) {
            float aa = age - ripple_t0[i];
            if (aa < 0.0f || aa > 0.42f) continue;
            float kk = aa / 0.42f;
            float inv = 1.0f - kk;
            float rr = 8.0f + ripple_rmax[i] * (1.0f - inv * inv);
            float al = ripple_a0[i] * (1.0f - kk) * sqrtf(1.0f - kk);
            r_ellipse_outline(ctx, snap->tap_x, snap->tap_y, rr, APP_FX_COL_RIPPLE_R,
                              APP_FX_COL_RIPPLE_G, APP_FX_COL_RIPPLE_B, al);
        }
    }
    float hk = r_smooth((t - t_tap - 0.14f) / 0.30f);
    float ha = 0.6f * hk * (1.0f - k_out);
    if (ha > 0.004f) {
        float wline = 140.0f * hk;
        int l = (int)(240.0f - wline * 0.5f);
        int r = (int)(240.0f + wline * 0.5f);
        int w = r - l + 1;
        r_fill_rect(ctx, l, 366, w, 2, APP_FX_COL_HAIRLINE_R, APP_FX_COL_HAIRLINE_G,
                    APP_FX_COL_HAIRLINE_B, ha);
        r_fill_rect(ctx, l, 424, w, 2, APP_FX_COL_HAIRLINE_R, APP_FX_COL_HAIRLINE_G,
                    APP_FX_COL_HAIRLINE_B, ha);
    }
    float tk = r_smooth((t - t_tap - 0.22f) / 0.42f);
    float ta = tk * (1.0f - k_out);
    if (ta > 0.004f) {
        float ty = 401.0f + (1.0f - tk) * 8.0f;
        Rectangle src = ctx->fx_src[APP_RENDER_FX_TEXT];
        int tw = (int)lroundf(src.width);
        int th = (int)lroundf(src.height);
        int x = (int)lroundf(240.0f - src.width * 0.5f);
        int y = (int)lroundf(ty - src.height * 0.5f);
        r_blit_topleft(ctx, ctx->fx.atlas.texture, src, x, y, tw, th, false,
                       r_color(255, 255, 255, r_a8(ta)));
    }
}

/* Shared vignette(242) + optional tap dark fade tail. Uses the composed
 * full-screen pass when available, otherwise falls back to the two Engine
 * calls in the same order. */
static void r_draw_vig_dark(render_ctx_t *ctx, Texture2D fx_tex,
                            const app_game_snapshot_t *snap,
                            const app_flower_timeline_t *tl, float t) {
    uint8_t dark_ta = 0;
    if (snap->has_tap) {
        float dark_start = snap->t_tap + tl->dark_in_off;
        if (t >= dark_start) {
            float dk = r_smooth((t - dark_start) / tl->dark_dur);
            if (dk > 0.004f) dark_ta = r_a8(dk);
        }
    }
    if (dark_ta && render_fast_draw_vignette_dark(ctx, dark_ta)) return;
    r_draw_fullscreen(ctx, fx_tex, ctx->fx_src[APP_RENDER_FX_VIGNETTE], 0.95f);
    if (dark_ta) r_fill_screen(ctx, r_color(0, 0, 0, dark_ta));
}

void render_draw_frame(render_ctx_t *ctx, app_game_handle_t game,
                       const app_game_snapshot_t *snap) {
    const app_flower_info_t *info = app_game_flower_info(game);
    const app_flower_palette_t *pal = &info->palette;
    const app_flower_timeline_t *tl = &info->timeline;
    ctx->cam_x = 0;
    ctx->cam_y = 0;
    if (!snap || !snap->active) {
        render_fast_clear(ctx, r_color(0, 0, 0, 255));
        return;
    }
    if (flower_prerender_try_draw(ctx, snap)) {
        return;
    }
    const float t = snap->design_t;
    compute_camera(tl, snap, t, &ctx->cam_x, &ctx->cam_y);

    Texture2D fx_tex = ctx->fx.atlas.texture;
    Texture2D hero_tex = ctx->hero.atlas.texture;
    app_sway_eval_t sway;
    app_game_eval_sway_at(game, t, &sway);
    uint32_t seg_count = app_game_sway_segments(game, ctx->segments,
                                                APP_RENDER_MAX_SWAY_SEGMENTS);

    /* Presentation terms are pure functions of the snapshot; compute them
     * before drawing so plate gates can verify exact layer preconditions. */
    const float hero_a = snap->hero_a;
    const float ufire = t - tl->fire;
    float gl_a = 0.0f;
    if (hero_a > 0.004f) {
        gl_a = hero_a * (0.12f + 0.22f * r_gauss((t - tl->reveal - 0.25f) / 0.38f));
        if (snap->has_shake2 && t >= snap->t_shake2) {
            if (t < snap->t_shake2 + 0.30f) {
                gl_a = 0.12f + 0.10f * r_gauss((t - snap->t_shake2 - 0.05f) / 0.15f);
            } else if (!sway.has_sway || t < snap->first_sway_t) {
                gl_a = 0.12f;
            }
        }
        bool in_sway = sway.has_sway && t >= snap->first_sway_t && t < snap->sway_seq_end;
        if (in_sway) {
            gl_a = 0.16f;
        } else if (sway.has_sway && t >= snap->sway_seq_end &&
                   (!snap->has_tap || t < snap->t_tap)) {
            gl_a = r_lerp(0.16f, 0.10f, r_clamp01((t - snap->sway_seq_end) / 0.26f));
        } else if (snap->has_tap && t >= snap->t_tap && t < snap->t_tap + tl->text_fade_off) {
            gl_a = 0.16f;
        }
    }
    float sheen = 0.0f;
    if (hero_a > 0.004f) {
        sheen = hero_a * (0.10f + 0.07f * r_gauss((t - tl->reveal - 0.30f) / 0.45f));
        bool sway_active = sway.has_sway && t >= snap->first_sway_t && t < snap->sway_seq_end;
        if (snap->has_shake2 && t >= snap->t_shake2 &&
            (!sway.has_sway || t < snap->first_sway_t)) {
            sheen = 0.08f;
        } else if (sway_active) {
            sheen = 0.10f;
        } else if (snap->has_tap && t >= snap->t_tap + tl->text_fade_off - 0.6f) {
            sheen = 0.16f;
        }
    }
    const float vig = 0.95f * (1.0f - 0.60f * r_smooth((t - tl->wake) / 0.10f) *
                                          (1.0f - r_smooth((t - (tl->fire + 0.14f)) / 0.12f)));

    /* Rest plate: exact precomposition of hero+ambient(24 a8 levels)+burst
     * textures plus the static glints/vignette tail. Live resting confetti
     * primitives and sheen are routed through the rest overlay state machine
     * in exact Engine layer order (primitive -> glints -> sheen -> vignette). */
    if (!ctx->coverage_mode && snap->phase == APP_PHASE_REST && ctx->cam_x == 0 &&
        ctx->cam_y == 0 && !sway.sway_branch && !snap->has_shake2 && !snap->has_swayed &&
        !snap->has_tap && r_a8(hero_a) == 255 && r_a8(gl_a) == 31 && vig >= 0.94f &&
        !(ufire >= 0.0f && ufire < 0.40f && 0.11f * r_gauss(ufire / 0.045f) > 0.004f) &&
        !(t >= tl->reveal - 0.05f && t < tl->reveal + 1.05f &&
          0.40f * r_gauss((t - (tl->reveal + 0.28f)) / 0.26f) > 0.004f)) {
        float amb = 0.45f * hero_a * (0.9f + 0.1f * sinf(t * 2.2f));
        if (amb > 0.003f) {
            int pidx = render_fast_rest_plate_index(ctx, r_a8(amb));
            int tick_rel = -1;
            {
                int tk = (int)lroundf((t - tl->wake) * 30.0f);
                int first = (int)ceilf((tl->land_deadline - tl->wake) * 30.0f - 1e-4f);
                if (fabsf(t - (tl->wake + (float)tk / 30.0f)) < 0.002f) tk -= first;
                else tk = -1;
                tick_rel = tk;
            }
            bool skip_prims = false;
            if (pidx >= 0 && render_fast_rest_path_available(ctx, tick_rel, t) &&
                render_fast_copy_rest_plate(ctx, pidx, tick_rel, &skip_prims)) {
                render_fast_set_suppress(ctx, true);
                if (!skip_prims) render_draw_burst_layer(ctx, game, snap, true, true);
                render_fast_set_suppress(ctx, false);
                draw_sheen(ctx, snap, tl, t, sheen);
                render_fast_rest_finish(ctx);
                return;
            }
        }
    }

    /* Pre-sway SWAY_READY plate: after scatter_done, before the first sway
     * gesture. Layers are bgd+hero480+ambient(level)+glints(31)+sheen(.08);
     * vignette(242) is a shared full-screen pass after sheen/tap. */
    if (!ctx->coverage_mode && snap->phase == APP_PHASE_SWAY_READY &&
        !sway.sway_branch && !snap->has_tap && snap->has_shake2 &&
        ctx->cam_x == 0 && ctx->cam_y == 0 &&
        r_a8(hero_a) == 255 && r_a8(gl_a) == 31 && vig >= 0.94f &&
        !(snap->t_shake2 >= 0.0f && t - snap->t_shake2 < 0.30f &&
          0.18f * r_gauss((t - snap->t_shake2 - 0.03f) / 0.055f) > 0.004f) &&
        render_fast_sway_ready_available(ctx)) {
        float amb = 0.45f * hero_a * (0.9f + 0.1f * sinf(t * 2.2f));
        if (amb > 0.003f &&
            render_fast_copy_sway_ready_plate(ctx, r_a8(amb))) {
            draw_sheen(ctx, snap, tl, t, sheen);
            render_fast_rest_finish(ctx);
            return;
        }
    }

    /* Rest + tap tail: tap recorded while the bouquet rests (before scatter).
     * Uses the glints(31|41) mid plate, applies live steady primitives and
     * sheen without vignette, then tap overlays, vignette and dark. */
    if (!ctx->coverage_mode && !sway.sway_branch && !snap->has_shake2 &&
        !snap->has_swayed && snap->has_tap && t >= snap->t_tap &&
        ctx->cam_x == 0 && ctx->cam_y == 0 &&
        r_a8(hero_a) == 255 && (r_a8(gl_a) == 31 || r_a8(gl_a) == 41) &&
        vig >= 0.94f &&
        !(ufire >= 0.0f && ufire < 0.40f && 0.11f * r_gauss(ufire / 0.045f) > 0.004f) &&
        !(t >= tl->reveal - 0.05f && t < tl->reveal + 1.05f &&
          0.40f * r_gauss((t - (tl->reveal + 0.28f)) / 0.26f) > 0.004f)) {
        float amb = 0.45f * hero_a * (0.9f + 0.1f * sinf(t * 2.2f));
        if (amb > 0.003f) {
            int pidx = render_fast_rest_plate_index(ctx, r_a8(amb));
            int tick_rel = -1;
            {
                int tk = (int)lroundf((t - tl->wake) * 30.0f);
                int first = (int)ceilf((tl->land_deadline - tl->wake) * 30.0f - 1e-4f);
                if (fabsf(t - (tl->wake + (float)tk / 30.0f)) < 0.002f) tk -= first;
                else tk = -1;
                tick_rel = tk;
            }
            if (pidx >= 0 &&
                render_fast_copy_rest_tap_plate(ctx, pidx, tick_rel,
                                                (uint8_t)r_a8(gl_a))) {
                render_fast_set_suppress(ctx, true);
                render_draw_burst_layer(ctx, game, snap, true, true);
                render_fast_set_suppress(ctx, false);
                draw_sheen(ctx, snap, tl, t, sheen);
                render_fast_rest_finish(ctx);
                render_fast_tap_begin(ctx);
                draw_tap(ctx, snap, tl, t);
                render_fast_tap_end(ctx);
                ctx->cam_x = 0;

                ctx->cam_y = 0;

                r_draw_vig_dark(ctx, fx_tex, snap, tl, t);
                return;
            }
        }
    }

    /* Sway-ready + tap tail (tap after scatter_done but before any sway).
     * Plate mid (glints 31 or 41), sheen without vignette, tap overlays,
     * then shared vignette and dark. */
    if (!ctx->coverage_mode && !sway.sway_branch && snap->scatter_done &&
        snap->has_tap && t >= snap->t_tap && ctx->cam_x == 0 && ctx->cam_y == 0 &&
        r_a8(hero_a) == 255 && (r_a8(gl_a) == 31 || r_a8(gl_a) == 41) &&
        vig >= 0.94f &&
        !(snap->t_shake2 >= 0.0f && t - snap->t_shake2 < 0.30f &&
          0.18f * r_gauss((t - snap->t_shake2 - 0.03f) / 0.055f) > 0.004f) &&
        render_fast_sway_ready_available(ctx)) {
        float amb = 0.45f * hero_a * (0.9f + 0.1f * sinf(t * 2.2f));
        if (amb > 0.003f) {
            const bool gl41 = r_a8(gl_a) == 41;
            const bool copied = gl41
                ? render_fast_copy_sway_ready_tap_plate(ctx, r_a8(amb))
                : render_fast_copy_sway_ready_mid_plate(ctx, r_a8(amb));
            if (copied) {
                draw_sheen(ctx, snap, tl, t, sheen);
                render_fast_finish_sheen_plain(ctx);
                render_fast_tap_begin(ctx);
                draw_tap(ctx, snap, tl, t);
                render_fast_tap_end(ctx);
                ctx->cam_x = 0;

                ctx->cam_y = 0;

                r_draw_vig_dark(ctx, fx_tex, snap, tl, t);
                return;
            }
        }
    }

    /* Post-sway steady plate: after the pose settles back to 480 identity,
     * petals have expired and echo is inactive. Layers are
     * sway_bg+hero480+soft(242)+glints(gl_a)+sheen+vignette(242). */
    if (!ctx->coverage_mode && sway.sway_branch && !snap->has_tap &&
        snap->phase == APP_PHASE_SWAY_READY && ctx->cam_x == 0 && ctx->cam_y == 0 &&
        r_a8(hero_a) == 255 && vig >= 0.94f &&
        t >= snap->sway_seq_end + 0.20f && r_a8(gl_a) >= 26 && r_a8(gl_a) <= 41 &&
        render_fast_post_sway_available(ctx)) {
        if (render_fast_copy_post_sway_plate(ctx, r_a8(gl_a), false)) {
            draw_sheen(ctx, snap, tl, t, sheen);
            render_fast_rest_finish(ctx);
            return;
        }
    }

    /* Post-sway steady + tap tail (tap after the pose settled): copy the
     * pre-vignette mid plate (glints included), apply sheen without vignette,
     * then live tap scrim/ripples/hairlines/text, vignette and dark fade. */
    if (!ctx->coverage_mode && sway.sway_branch && snap->has_tap && t >= snap->t_tap &&
        ctx->cam_x == 0 && ctx->cam_y == 0 && r_a8(hero_a) == 255 && vig >= 0.94f &&
        t >= snap->sway_seq_end + 0.20f && r_a8(gl_a) >= 26 && r_a8(gl_a) <= 41 &&
        render_fast_post_sway_available(ctx)) {
        if (render_fast_copy_post_sway_plate(ctx, r_a8(gl_a), true)) {
            draw_sheen(ctx, snap, tl, t, sheen);
            render_fast_finish_sheen_plain(ctx);
            render_fast_tap_begin(ctx);
            draw_tap(ctx, snap, tl, t);
            render_fast_tap_end(ctx);
            ctx->cam_x = 0;

            ctx->cam_y = 0;

            r_draw_vig_dark(ctx, fx_tex, snap, tl, t);
            return;
        }
    }

    /* Sway branch fast path: opaque pose + soft folded into one pass, then the
     * regular fast helpers for sway petals, glints, sheen, tap, vignette and
     * dark. Overlay flashes/camera shake fall back to the layered path. */
    if (!ctx->coverage_mode && sway.sway_branch && ctx->cam_x == 0 && ctx->cam_y == 0 &&
        r_a8(hero_a) == 255 && vig >= 0.94f &&
        !(ufire >= 0.0f && ufire < 0.40f && 0.11f * r_gauss(ufire / 0.045f) > 0.004f) &&
        !(t >= tl->reveal - 0.05f && t < tl->reveal + 1.05f &&
          0.40f * r_gauss((t - (tl->reveal + 0.28f)) / 0.26f) > 0.004f) &&
        !(snap->has_shake2 && t - snap->t_shake2 >= 0.0f && t - snap->t_shake2 < 0.30f &&
          0.18f * r_gauss((t - snap->t_shake2 - 0.03f) / 0.055f) > 0.004f)) {
        bool full_fused = false;
        if (!snap->has_tap && render_fast_sway_overlay_available(ctx)) {
            const bool gl_on = gl_a > 0.003f;
            const uint8_t gl_ta = gl_on ? (uint8_t)r_a8(gl_a) : 0u;
            render_fast_sway_petal_begin(ctx);
            render_fast_confetti_begin(ctx);
            render_draw_sway_petals(ctx, game, t, seg_count);
            render_fast_confetti_end(ctx);
            if (render_fast_sway_petal_end(ctx)) {
                render_fast_sway_sheen_begin(ctx);
                draw_sheen(ctx, snap, tl, t, sheen);
                full_fused = render_fast_sway_full_finish(
                    ctx, sway.pose_cx, sway.pose_cy, sway.pose_size, sway.pose_rot,
                    242u, gl_ta, 242u);
            }
            render_fast_sway_full_abort(ctx);
        }
        if (full_fused) {
            ctx->cam_x = 0;
            ctx->cam_y = 0;
            return;
        }
        if (render_fast_sway_base(ctx, sway.pose_cx, sway.pose_cy, sway.pose_size,
                                  sway.pose_rot, 242)) {
            render_fast_confetti_begin(ctx);
            render_draw_sway_petals(ctx, game, t, seg_count);
            render_fast_confetti_end(ctx);
            if (!snap->has_tap && render_fast_sway_overlay_available(ctx)) {
                const bool gl_on = gl_a > 0.003f;
                render_fast_sway_sheen_begin(ctx);
                draw_sheen(ctx, snap, tl, t, sheen);
                if (render_fast_sway_overlay_finish(
                        ctx, gl_on ? (uint8_t)r_a8(gl_a) : 0u, 242u)) {
                    ctx->cam_x = 0;
                    ctx->cam_y = 0;
                    return;
                }
            }
            if (gl_a > 0.003f) {
                r_draw_fullscreen(ctx, hero_tex, ctx->hero_src[APP_RENDER_HERO_GLINTS], gl_a);
            }
            draw_sheen(ctx, snap, tl, t, sheen);
            render_fast_tap_begin(ctx);
            draw_tap(ctx, snap, tl, t);
            render_fast_tap_end(ctx);
            ctx->cam_x = 0;

            ctx->cam_y = 0;

            r_draw_vig_dark(ctx, fx_tex, snap, tl, t);
            return;
        }
    }

    /* Show/charge plate: clear(bgd) + table_light(alpha=235) when nothing is
     * drawn between them and the camera is unshifted. */
    bool show_plate = false;
    if (!ctx->coverage_mode && !sway.sway_branch && !(hero_a > 0.004f) &&
        ctx->cam_x == 0 && ctx->cam_y == 0 &&
        !(ufire >= 0.0f && ufire < 0.40f && 0.11f * r_gauss(ufire / 0.045f) > 0.004f) &&
        !(t >= tl->reveal - 0.05f && t < tl->reveal + 1.05f &&
          0.40f * r_gauss((t - (tl->reveal + 0.28f)) / 0.26f) > 0.004f) &&
        !(snap->has_shake2 && t - snap->t_shake2 >= 0.0f && t - snap->t_shake2 < 0.30f &&
          0.18f * r_gauss((t - snap->t_shake2 - 0.03f) / 0.055f) > 0.004f)) {
        float uf = t - tl->wake;
        float tl_light = r_smooth((uf + 0.03f) / 0.12f) *
                         (1.0f - r_smooth((t - (tl->fire + 0.13f)) / 0.10f));
        if (tl_light == 1.0f) {
            show_plate = render_fast_copy_show_plate(ctx);
        }
    }
    if (!show_plate) {
        render_fast_clear(ctx, r_color(pal->bgd[0], pal->bgd[1], pal->bgd[2], 255));
    }

    /* ---------- hero branch: cover phase or gesture-driven sway stage ---------- */
    if (!sway.sway_branch) {
        if (hero_a > 0.004f) {
            r_draw_fullscreen(ctx, hero_tex, ctx->hero_src[APP_RENDER_HERO_480], hero_a);
            float amb = 0.45f * hero_a * (0.9f + 0.1f * sinf(t * 2.2f));
            if (amb > 0.003f) {
                r_draw_fullscreen(ctx, fx_tex, ctx->fx_src[APP_RENDER_FX_AMBIENT], amb);
            }
        }
    } else {
        r_fill_rect(ctx, 0, 0, APP_RENDER_W, APP_RENDER_H, pal->sway_bg[0], pal->sway_bg[1],
                    pal->sway_bg[2], 1.0f);
        if (sway.echo_active && seg_count > 0) {
            bool hi = seg_count < 2 || t < ctx->segments[1].t0 + 0.24f;
            bool lo = seg_count >= 2 && t >= ctx->segments[1].t0 - 0.05f;
            if (hi) draw_echo_pair(ctx, game, t);
            if (lo) draw_echo_pair(ctx, game, t);
        }
        draw_hero_pose(ctx, sway.pose_cx, sway.pose_cy, sway.pose_size, sway.pose_rot);
        r_draw_fullscreen(ctx, fx_tex, ctx->fx_src[APP_RENDER_FX_SOFT], 0.95f);
    }

    /* ---------- pop flash ---------- */
    if (ufire >= 0.0f && ufire < 0.40f) {
        float fa2 = 0.11f * r_gauss(ufire / 0.045f);
        if (fa2 > 0.004f) {
            r_fill_screen(ctx, r_color(APP_FX_COL_FIRE_WASH_R, APP_FX_COL_FIRE_WASH_G,
                                       APP_FX_COL_FIRE_WASH_B, r_a8(fa2)));
        }
    }
    /* ---------- reveal bloom ---------- */
    if (t >= tl->reveal - 0.05f && t < tl->reveal + 1.05f) {
        float ba = 0.40f * r_gauss((t - (tl->reveal + 0.28f)) / 0.26f);
        if (ba > 0.004f) {
            r_draw_fullscreen(ctx, fx_tex, ctx->fx_src[APP_RENDER_FX_BLOOM], ba);
        }
    }
    /* ---------- shake-2 scatter flash ---------- */
    if (snap->has_shake2) {
        float u2f = t - snap->t_shake2;
        if (u2f >= 0.0f && u2f < 0.30f) {
            float fa = 0.18f * r_gauss((u2f - 0.03f) / 0.055f);
            if (fa > 0.004f) {
                r_fill_screen(ctx, r_color(APP_FX_COL_SHAKE_FLASH_R, APP_FX_COL_SHAKE_FLASH_G,
                                           APP_FX_COL_SHAKE_FLASH_B, r_a8(fa)));
            }
        }
    }

    /* ---------- petals / confetti ---------- */
    if (!sway.sway_branch) {
        render_fast_confetti_begin(ctx);
        render_draw_burst_layer(ctx, game, snap, true, true);
        render_fast_confetti_end(ctx);
    } else {
        render_fast_confetti_begin(ctx);
        render_draw_sway_petals(ctx, game, t, seg_count);
        render_fast_confetti_end(ctx);
    }

    /* ---------- glints / sheen (only once the bouquet is on screen) ---------- */
    if (gl_a > 0.003f) {
        r_draw_fullscreen(ctx, hero_tex, ctx->hero_src[APP_RENDER_HERO_GLINTS], gl_a);
    }
    draw_sheen(ctx, snap, tl, t, sheen);

    /* ---------- tap text ---------- */
    render_fast_tap_begin(ctx);
    draw_tap(ctx, snap, tl, t);
    render_fast_tap_end(ctx);

    /* ---------- vignette ---------- */
    r_draw_fullscreen(ctx, fx_tex, ctx->fx_src[APP_RENDER_FX_VIGNETTE],
                      vig >= 0.94f ? 0.95f : vig);

    /* ---------- fade to black (unshifted, after the camera shake) ---------- */
    ctx->cam_x = 0;
    ctx->cam_y = 0;
    if (snap->has_tap) {
        float dark_start = snap->t_tap + tl->dark_in_off;
        if (t >= dark_start) {
            float dk = r_smooth((t - dark_start) / tl->dark_dur);
            if (dk > 0.004f) {
                r_fill_screen(ctx, r_color(0, 0, 0, r_a8(dk)));
            }
        }
    }
}
