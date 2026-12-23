// SPDX-License-Identifier: Apache-2.0
/* Particle/FX layer: poppers, muzzle flashes, streaks, contact shadows, petal
 * and confetti passes, puffs and sway petals. Mirrors draw_burst() in
 * tools/design/anim/render.py; all geometry is evaluated by app_game. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "private/render_internal.h"

#define R_PI 3.14159265358979323846f
#define R_TWO_PI 6.28318530717958647692f
#define R_C45 0.70710678f

static inline float b_clamp01(float x) {
    if (x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

static inline float b_smooth(float x) {
    x = b_clamp01(x);
    return x * x * (3.0f - 2.0f * x);
}

static inline float b_lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

static float b_ease_out(float x, float power) {
    float inv = 1.0f - x;
    if (power == 2.0f) return 1.0f - inv * inv;
    if (power == 1.5f) return 1.0f - inv * sqrtf(inv);
    return 1.0f - powf(inv, power);
}

static void proj3(float X, float Y, float z, float *sx, float *sy, float *s) {
    float k = APP_FX_HCAM / (APP_FX_HCAM - z);
    *sx = APP_FX_PCX + (X - APP_FX_PCX) * k;
    *sy = APP_FX_PCY + (Y - APP_FX_PCY) * k;
    *s = k;
}

/* Coverage verification draws white shapes so framebuffer channels equal the
 * accumulated layer alpha (cov.py measures the alpha channel). */
static void layer_rgb(const render_ctx_t *ctx, uint8_t r, uint8_t g, uint8_t b,
                      uint8_t *out_r, uint8_t *out_g, uint8_t *out_b) {
    if (ctx->coverage_mode) {
        *out_r = 255;
        *out_g = 255;
        *out_b = 255;
    } else {
        *out_r = r;
        *out_g = g;
        *out_b = b;
    }
}

static void draw_fx_center(render_ctx_t *ctx, int frame, float cx, float cy, int scale,
                           float alpha) {
    if (alpha <= 0.004f) return;
    Rectangle src = ctx->fx_src[frame];
    int w = (int)lroundf(src.width) * scale;
    int h = (int)lroundf(src.height) * scale;
    r_blit_center(ctx, ctx->fx.atlas.texture, src, cx, cy, w, h, false, 0.0f,
                  r_color(255, 255, 255, r_a8(alpha)));
}

static void fill_streak(render_ctx_t *ctx, float x0, float y0, float x1, float y1, float w,
                        uint8_t r, uint8_t g, uint8_t b, float a) {
    float dx = x1 - x0, dy = y1 - y0;
    float L = hypotf(dx, dy);
    if (L < 1.0f || a <= 0.012f) return;
    float nx = -dy / L, ny = dx / L;
    float mx = x0 + dx * 0.72f, my = y0 + dy * 0.72f;
    float hw = w * 0.5f;
    uint8_t cr, cg, cb;
    layer_rgb(ctx, r, g, b, &cr, &cg, &cb);
    r_fill_quad(ctx, x0, y0, mx + nx * hw, my + ny * hw, x1, y1, mx - nx * hw, my - ny * hw,
                cr, cg, cb, a);
}

static void draw_pop_sparks(render_ctx_t *ctx, float t, const app_flower_timeline_t *tl,
                            const float *ox, const float *oy) {
    for (int i = 0; i < APP_FX_SPARK_COUNT; ++i) {
        const app_fx_spark_t *sp = &app_fx_sparks[i];
        float t0 = tl->fire + sp->t0_rel;
        float t1 = tl->fire + sp->t1_rel;
        if (!(t0 <= t && t <= t1)) continue;
        float k = (t - t0) / (t1 - t0);
        float ramp = k * 7.0f < 1.0f ? k * 7.0f : 1.0f;
        float a = 0.92f * (1.0f - powf(k, 5.0f)) * ramp;
        if (a <= 0.02f) continue;
        const app_fx_popper_t *P = &app_fx_poppers[sp->pi];
        float mx = P->mx + ox[sp->pi];
        float my = P->my + oy[sp->pi];
        float rh = b_lerp(sp->r0, sp->r_in, k * k);
        float k2 = k - 0.18f;
        if (k2 < 0.0f) k2 = 0.0f;
        float rt = b_lerp(sp->r0, sp->r_in, k2 * k2);
        float hx = mx + sp->dx * rh, hy = my + sp->dy * rh;
        float tx = mx + sp->dx * rt, ty = my + sp->dy * rt;
        uint8_t cr, cg, cb;
        layer_rgb(ctx, APP_FX_COL_SPARK_R, APP_FX_COL_SPARK_G, APP_FX_COL_SPARK_B, &cr, &cg,
                  &cb);
        fill_streak(ctx, tx, ty, hx, hy, sp->w * (0.45f + 0.65f * k), cr, cg, cb, a);
        float rr = sp->w * (0.42f + 0.35f * k);
        layer_rgb(ctx, APP_FX_COL_SPARK_HEAD_R, APP_FX_COL_SPARK_HEAD_G,
                  APP_FX_COL_SPARK_HEAD_B, &cr, &cg, &cb);
        r_ellipse_fill(ctx, hx, hy, rr, rr, cr, cg, cb, a);
    }
}

static void draw_poppers(render_ctx_t *ctx, float t, const app_flower_timeline_t *tl) {
    if (t < tl->wake - 1e-6f) return;
    float uf = t - tl->wake;
    float u = t - tl->fire;
    if (u > -1e-6f && u < 0.0f) u = 0.0f;
    float tl_light = b_smooth((uf + 0.03f) / 0.12f) *
                     (1.0f - b_smooth((t - (tl->fire + 0.13f)) / 0.10f));
    if (tl_light > 0.004f) {
        if (!render_fast_take_table_light(ctx)) {
            r_draw_fullscreen(ctx, ctx->fx.atlas.texture,
                              ctx->fx_src[APP_RENDER_FX_TABLE_LIGHT], 0.92f * tl_light);
        }
    }
    float pfade = 1.0f;
    if (u > 0.0f) pfade = 1.0f - b_smooth((u - 0.26f) / 0.20f);
    float charge = u < 0.0f ? b_clamp01(1.0f - (tl->fire - t) / 0.36f) : 1.0f;
    float ox[APP_FX_POPPER_COUNT], oy[APP_FX_POPPER_COUNT];
    for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
        const app_fx_popper_t *P = &app_fx_poppers[i];
        if (u < 0.0f) {
            float trem = 0.85f * sinf(R_TWO_PI * 26.0f * uf + (float)i * 1.7f) *
                         powf(charge, 1.5f);
            ox[i] = P->fx * (1.8f * charge + trem);
            oy[i] = P->fy * (1.8f * charge + trem);
        } else {
            float rec = 12.0f * expf(-u / 0.085f) * sinf(R_TWO_PI * u / 0.15f);
            ox[i] = P->bx * rec;
            oy[i] = P->by * rec;
        }
    }
    if (pfade > 0.004f) {
        Color shadow_tint = r_color(255, 255, 255, r_a8(0.94f * pfade));
        for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
            const app_fx_popper_t *P = &app_fx_poppers[i];
            int x = (int)lroundf(P->sx0 + ox[i]);
            int y = (int)lroundf(P->sy0 + oy[i]);
            if (x < 0) x = 0;
            if (y < 0) y = 0;
            r_blit_topleft(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_POPSH(i)], x,
                           y, (int)lroundf(P->sw), (int)lroundf(P->sh), false, shadow_tint);
        }
        Color sprite_tint = r_color(255, 255, 255, r_a8(pfade));
        for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
            const app_fx_popper_t *P = &app_fx_poppers[i];
            int x = (int)lroundf(P->x0 + ox[i]);
            int y = (int)lroundf(P->y0 + oy[i]);
            if (x < 0) x = 0;
            if (y < 0) y = 0;
            r_blit_topleft(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_POP(i)], x, y,
                           (int)lroundf(P->w), (int)lroundf(P->h), false, sprite_tint);
        }
    }
    if (uf >= 0.0f && uf < 0.34f && pfade > 0.01f) {
        for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
            const app_fx_popper_t *P = &app_fx_poppers[i];
            float k = b_clamp01((uf - (float)i * 0.018f) / 0.26f);
            if (k > 0.0f && k < 1.0f) {
                float strength = (0.35f + 0.65f * powf(sinf(R_PI * k), 0.6f)) * pfade;
                if (strength <= 0.01f) continue;
                int stage = (int)(k * (float)APP_FX_GLINT_STAGES);
                if (stage < 0) stage = 0;
                if (stage >= APP_FX_GLINT_STAGES) stage = APP_FX_GLINT_STAGES - 1;
                int x = (int)lroundf(P->x0 + ox[i]);
                int y = (int)lroundf(P->y0 + oy[i]);
                r_blit_topleft(ctx, ctx->fx.atlas.texture,
                               ctx->fx_src[APP_RENDER_FX_GLINT(i, stage)], x, y,
                               (int)lroundf(P->w), (int)lroundf(P->h), false,
                               r_color(255, 255, 255, r_a8(strength)));
            }
        }
    }
    if (u < 0.0f && charge > 0.0f) {
        float fl = 0.92f + 0.08f * sinf(R_TWO_PI * 19.0f * uf);
        float ci = powf(charge, 1.8f) * fl;
        for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
            const app_fx_popper_t *P = &app_fx_poppers[i];
            draw_fx_center(ctx, APP_RENDER_FX_CH_HALO, P->mx, P->my, 2, 0.42f * ci);
        }
        for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
            const app_fx_popper_t *P = &app_fx_poppers[i];
            draw_fx_center(ctx, APP_RENDER_FX_CH_CORE, P->mx, P->my, 2, 0.95f * ci);
        }
        for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
            const app_fx_popper_t *P = &app_fx_poppers[i];
            draw_fx_center(ctx, APP_RENDER_FX_CH_HOT, P->mx, P->my, 2,
                           0.95f * powf(charge, 3.0f));
        }
        draw_pop_sparks(ctx, t, tl, ox, oy);
    }
    if (u >= 0.0f && u < 0.50f) {
        float fh = 0.92f * expf(-u / 0.115f);
        float fc = expf(-(u / 0.055f) * (u / 0.055f));
        if (fh > 0.004f) {
            for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
                const app_fx_popper_t *P = &app_fx_poppers[i];
                draw_fx_center(ctx, APP_RENDER_FX_FIRE_HALO, P->mx + P->fx * 12.0f,
                               P->my + P->fy * 12.0f, 2, fh);
            }
        }
        if (fc > 0.004f) {
            for (int i = 0; i < APP_FX_POPPER_COUNT; ++i) {
                const app_fx_popper_t *P = &app_fx_poppers[i];
                draw_fx_center(ctx, APP_RENDER_FX_FIRE_CORE, P->mx + P->fx * 8.0f,
                               P->my + P->fy * 8.0f, 2, fc);
            }
        }
    }
}

static void draw_streaks(render_ctx_t *ctx, float t, float fire) {
    if (!(t >= fire && t < fire + 0.30f)) return;
    uint8_t cr, cg, cb;
    layer_rgb(ctx, APP_FX_COL_STREAK_R, APP_FX_COL_STREAK_G, APP_FX_COL_STREAK_B, &cr, &cg,
              &cb);
    for (int i = 0; i < APP_FX_STREAK_COUNT; ++i) {
        const app_fx_streak_t *s = &app_fx_streaks[i];
        float age = t - (fire + s->t0_rel);
        if (age < 0.0f || age > s->dur) continue;
        float k = age / s->dur;
        float a = s->a * powf(sinf(R_PI * k), 0.7f);
        float ux = cosf(s->ang), uy = sinf(s->ang);
        float nh = s->r0 + s->travel * b_ease_out(k, 1.8f);
        float nt = nh - s->len * (0.35f + 0.65f * k);
        if (nt < 2.0f) nt = 2.0f;
        float tX = s->x + ux * nt * R_C45;
        float tY = s->y + uy * nt * R_C45;
        float tZ = APP_FX_POP_ZM + nt * R_C45;
        float hX = s->x + ux * nh * R_C45;
        float hY = s->y + uy * nh * R_C45;
        float hZ = APP_FX_POP_ZM + nh * R_C45;
        if (hZ > APP_FX_HCAM - 60.0f) hZ = APP_FX_HCAM - 60.0f;
        float tx, ty, ts, hx, hy, hs;
        proj3(tX, tY, tZ, &tx, &ty, &ts);
        proj3(hX, hY, hZ, &hx, &hy, &hs);
        float w = s->w * (0.5f + 0.5f * sinf(R_PI * k)) * (0.6f + 0.4f * hs);
        fill_streak(ctx, tx, ty, hx, hy, w, cr, cg, cb, a);
    }
}

static void draw_puffs(render_ctx_t *ctx, float t, float fire, bool has_shake2,
                       float t_shake2) {
    for (int i = 0; i < APP_FX_POP_PUFF_COUNT; ++i) {
        const app_fx_pop_puff_t *pf = &app_fx_pop_puffs[i];
        float age = t - (fire + pf->t0_rel);
        if (age < 0.0f || age > pf->life) continue;
        float k = age / pf->life;
        float r = pf->v / pf->k * (1.0f - expf(-pf->k * age));
        float x = pf->x + cosf(pf->ang) * r;
        float y = pf->y + sinf(pf->ang) * r;
        float a = powf(1.0f - k, 1.3f) * 0.92f;
        float sz = pf->s * (0.6f + 0.4f * (1.0f - k));
        uint8_t cr, cg, cb;
        layer_rgb(ctx, pf->col[0], pf->col[1], pf->col[2], &cr, &cg, &cb);
        r_ellipse_fill(ctx, x, y, sz * 0.5f, sz * 0.5f, cr, cg, cb, a);
    }
    if (!has_shake2) return;
    uint8_t cr, cg, cb;
    layer_rgb(ctx, APP_FX_COL_PUFF_R, APP_FX_COL_PUFF_G, APP_FX_COL_PUFF_B, &cr, &cg, &cb);
    for (int i = 0; i < APP_FX_BLOW_PUFF_COUNT; ++i) {
        const app_fx_blow_puff_t *pf = &app_fx_blow_puffs[i];
        float age = t - (t_shake2 + pf->t0_rel);
        if (age < 0.0f || age > pf->life) continue;
        float k = age / pf->life;
        float f = (1.0f - expf(-pf->k * age)) / pf->k;
        float x = pf->x + pf->vx * f;
        float y = pf->y + pf->vy * f;
        float a = powf(1.0f - k, 1.4f) * 0.55f;
        float sz = pf->s * (0.6f + 0.4f * (1.0f - k));
        r_ellipse_fill(ctx, x, y, sz * 0.5f, sz * 0.5f, cr, cg, cb, a);
    }
}

void render_draw_petal(render_ctx_t *ctx, uint8_t pv, float width, float cx, float cy,
                       float rot_design, bool flip, bool back, float squash, float alpha,
                       const uint8_t tint[3]) {
    if (!(alpha > 0.004f)) return;
    if (pv >= APP_FX_PETAL_VARIANTS) pv = 0;
    uint8_t a = r_a8(alpha);
    if (!a) return;
    int ww = (int)lroundf(width);
    if (ww < 2) ww = 2;
    int hh0 = (int)lroundf((float)ww * app_fx_petal_aspect[pv]);
    if (hh0 < 2) hh0 = 2;
    int hh = hh0;
    if (fabsf(squash - 1.0f) > 0.01f) {
        hh = (int)lroundf((float)hh0 * squash);
        if (hh < 2) hh = 2;
    }
    /* Choose the smallest baked tier at least as wide as the target sprite:
     * downsampling (source >= dest) keeps nearest-sample edge error <= 0.5 px
     * in destination space, whereas upsampling a smaller tier amplifies the
     * source-pixel quantization above 0.5 px. */
    int tier = APP_FX_PETAL_TIERS - 1;
    for (int i = 0; i < APP_FX_PETAL_TIERS; ++i) {
        if ((int)app_fx_petal_tier_width[i] >= ww) {
            tier = i;
            break;
        }
    }
    if (ctx->coverage_mode) {
        if (!ctx->mask_available) return;
        r_blit_center(ctx, ctx->mask.atlas.texture, ctx->mask_src[back ? 1 : 0][pv][tier], cx,
                      cy, ww, hh, flip, rot_design, r_color(255, 255, 255, a));
        return;
    }
    r_blit_center(ctx, ctx->petals.atlas.texture, ctx->petal_src[back ? 1 : 0][pv][tier], cx,
                  cy, ww, hh, flip, rot_design, r_color(tint[0], tint[1], tint[2], a));
}

void render_draw_petal_fx(render_ctx_t *ctx, const app_particle_draw_t *st, float width,
                          float alpha) {
    render_draw_petal(ctx, st->pv, width, st->x, st->y, st->rot, st->flip, st->back, st->sq,
                      alpha, st->tint);
}

static void sort_items(uint16_t *order, uint16_t *tmp, const float *key, int n) {
    for (int width = 1; width < n; width *= 2) {
        for (int lo = 0; lo < n; lo += 2 * width) {
            int mid = lo + width;
            if (mid > n) mid = n;
            int hi = lo + 2 * width;
            if (hi > n) hi = n;
            int i = lo, j = mid, k = lo;
            while (i < mid && j < hi) {
                uint16_t a = order[i], b = order[j];
                bool take_a = key[a] < key[b] || (key[a] == key[b] && a < b);
                tmp[k++] = take_a ? order[i++] : order[j++];
            }
            while (i < mid) tmp[k++] = order[i++];
            while (j < hi) tmp[k++] = order[j++];
        }
        /* Each merge level wrote every slot of tmp; copy back before the next level. */
        for (int i = 0; i < n; ++i) order[i] = tmp[i];
    }
}

static void draw_petals(render_ctx_t *ctx, app_game_handle_t game, float t) {
    uint32_t total = app_game_petal_count(game);
    if (total > APP_RENDER_MAX_PETALS) total = APP_RENDER_MAX_PETALS;
    int n = 0;
    for (uint32_t i = 0; i < total; ++i) {
        app_particle_draw_t st;
        if (!app_game_eval_petal_at(game, i, t, &st)) continue;
        if (!(st.alpha > 0.004f)) continue;
        ctx->pstate[i] = st;
        ctx->pkey[i] = st.mode == APP_PARTICLE_MODE_REST ? st.Y * 2.0f : 1000.0f + st.z;
        ctx->porder[n++] = (uint16_t)i;
    }
    if (n == 0) return;
    sort_items(ctx->porder, ctx->ptmp, ctx->pkey, n);
    static const float ghost_dt[2] = {0.033f, 0.066f};
    static const float ghost_am[2] = {0.26f, 0.11f};
    for (int oi = 0; oi < n; ++oi) {
        uint32_t idx = ctx->porder[oi];
        const app_particle_draw_t *st = &ctx->pstate[idx];
        if (st->mode == APP_PARTICLE_MODE_FLY) {
            app_particle_draw_t g1;
            bool has_g1 = app_game_eval_petal_at(game, idx, t - 0.04f, &g1);
            float sp = 0.0f;
            if (has_g1 && g1.mode == APP_PARTICLE_MODE_FLY) {
                sp = hypotf(st->x - g1.x, st->y - g1.y) / 0.04f;
            }
            if (sp > 330.0f) {
                for (int k = 0; k < 2; ++k) {
                    app_particle_draw_t gs;
                    if (app_game_eval_petal_at(game, idx, t - ghost_dt[k], &gs) &&
                        gs.mode == APP_PARTICLE_MODE_FLY) {
                        render_draw_petal_fx(ctx, &gs, gs.w, st->alpha * ghost_am[k]);
                    }
                }
            } else if (sp > 160.0f && has_g1 && g1.mode == APP_PARTICLE_MODE_FLY) {
                render_draw_petal_fx(ctx, &g1, g1.w, st->alpha * 0.16f);
            }
        }
        render_draw_petal_fx(ctx, st, st->w, st->alpha);
    }
}

static void draw_confetti_piece(render_ctx_t *ctx, const app_particle_draw_t *p, float w,
                                float h, float x, float y, float ang, float sq, float alpha,
                                float shade, float bright) {
    if (!(alpha > 0.012f)) return;
    float col[3] = {(float)p->col[0], (float)p->col[1], (float)p->col[2]};
    if (shade != 1.0f) {
        for (int i = 0; i < 3; ++i) {
            float v = roundf(col[i] * shade);
            if (v < 0.0f) v = 0.0f;
            if (v > 255.0f) v = 255.0f;
            col[i] = v;
        }
    }
    if (bright > 0.0f) {
        for (int i = 0; i < 3; ++i) {
            float v = col[i] + (255.0f - col[i]) * bright;
            col[i] = (float)(int)v;
        }
    }
    uint8_t cr = (uint8_t)(int)col[0];
    uint8_t cg = (uint8_t)(int)col[1];
    uint8_t cb = (uint8_t)(int)col[2];
    if (ctx->coverage_mode) {
        cr = 255;
        cg = 255;
        cb = 255;
    }
    if (p->ckind == 1) {
        float rad = w * 0.5f * (0.55f + 0.45f * (sq > 0.35f ? sq : 0.35f));
        r_ellipse_fill(ctx, x, y, rad, rad, cr, cg, cb, alpha);
        return;
    }
    /* Reference draw_confetto feeds rot through cos/sin without a degree
     * conversion; keep that convention so orientation matches. */
    float ca = cosf(ang), sa = sinf(ang);
    float hw = w * 0.5f;
    float hh = h * 0.5f * sq;
    if (hh < 0.55f) hh = 0.55f;
    float x0 = x + (-hw) * ca - (-hh) * sa, y0 = y + (-hw) * sa + (-hh) * ca;
    float x1 = x + hw * ca - (-hh) * sa, y1 = y + hw * sa + (-hh) * ca;
    float x2 = x + hw * ca - hh * sa, y2 = y + hw * sa + hh * ca;
    float x3 = x + (-hw) * ca - hh * sa, y3 = y + (-hw) * sa + hh * ca;
    r_fill_quad(ctx, x0, y0, x1, y1, x2, y2, x3, y3, cr, cg, cb, alpha);
    if ((p->flags & APP_PARTICLE_FLAG_CROSS) != 0 && sq > 0.6f && alpha > 0.5f) {
        float hl = w * 0.72f;
        uint8_t cross_a = (uint8_t)(b_clamp01(alpha) * 190.0f);
        int ix = (int)lroundf(x), iy = (int)lroundf(y), ihl = (int)lroundf(hl);
        r_line_1px(ctx, ix - ihl, iy, ix + ihl, iy, 255, 255, 255,
                   (float)cross_a / 255.0f);
        r_line_1px(ctx, ix, iy - ihl, ix, iy + ihl, 255, 255, 255,
                   (float)cross_a / 255.0f);
    }
}

static void draw_confetti_pass(render_ctx_t *ctx, app_game_handle_t game, float t,
                               bool front) {
    if (render_fast_rest_steady_confetti(ctx, t, front)) return;
    uint32_t total = app_game_confetti_count(game);
    if (total > APP_RENDER_MAX_CONFETTI) total = APP_RENDER_MAX_CONFETTI;
    int n = 0;
    for (uint32_t i = 0; i < total; ++i) {
        app_particle_draw_t st;
        if (!app_game_eval_confetti_at(game, i, t, &st)) continue;
        if (!(st.alpha > 0.012f)) continue;
        bool is_front = (st.flags & APP_PARTICLE_FLAG_FRONT) != 0;
        if (is_front != front) continue;
        ctx->cstate[i] = st;
        ctx->ckey[i] = st.mode == APP_PARTICLE_MODE_REST
                           ? st.Y * 2.0f + (front ? 0.9f : 0.0f)
                           : 1000.0f + st.z;
        ctx->corder[n++] = (uint16_t)i;
    }
    if (n == 0) return;
    sort_items(ctx->corder, ctx->ctmp, ctx->ckey, n);
    if (!front) render_fast_set_prim_back(ctx, true);
    static const float ghost_dt[2] = {0.033f, 0.066f};
    static const float ghost_am[2] = {0.32f, 0.14f};
    for (int oi = 0; oi < n; ++oi) {
        uint32_t idx = ctx->corder[oi];
        const app_particle_draw_t *st = &ctx->cstate[idx];
        if (st->mode == APP_PARTICLE_MODE_FLY) {
            app_particle_draw_t g1;
            bool has_g1 = app_game_eval_confetti_at(game, idx, t - 0.04f, &g1);
            float sp = 0.0f;
            if (has_g1 && g1.mode == APP_PARTICLE_MODE_FLY) {
                sp = hypotf(st->x - g1.x, st->y - g1.y) / 0.04f;
            }
            if (sp > 330.0f) {
                for (int k = 0; k < 2; ++k) {
                    app_particle_draw_t gs;
                    if (app_game_eval_confetti_at(game, idx, t - ghost_dt[k], &gs) &&
                        gs.mode == APP_PARTICLE_MODE_FLY) {
                        draw_confetti_piece(ctx, st, gs.w, gs.h, gs.x, gs.y, gs.rot, gs.sq,
                                            st->alpha * ghost_am[k], gs.shade, 0.0f);
                    }
                }
            } else if (sp > 160.0f && has_g1 && g1.mode == APP_PARTICLE_MODE_FLY) {
                draw_confetti_piece(ctx, st, g1.w, g1.h, g1.x, g1.y, g1.rot, g1.sq,
                                    st->alpha * 0.16f, g1.shade, 0.0f);
            }
        }
        draw_confetti_piece(ctx, st, st->w, st->h, st->x, st->y, st->rot, st->sq, st->alpha,
                            st->shade, st->bright);
    }
    if (!front) render_fast_set_prim_back(ctx, false);
}

static float shadow_env(float z) {
    if (z <= 0.0f) return 1.0f;
    if (z < 280.0f) return 1.0f - 0.88f * b_smooth(z / 280.0f);
    float k = (z - 280.0f) / 130.0f;
    if (k > 1.0f) k = 1.0f;
    return 0.12f * (1.0f - k);
}

static void draw_shadow(render_ctx_t *ctx, float cx, float cy, float w, float rot,
                        float alpha) {
    if (alpha <= 0.004f) return;
    int sw = (int)lroundf(w);
    if (sw < 2) sw = 2;
    int sh = (int)lroundf(w * 0.62f);
    if (sh < 2) sh = 2;
    r_blit_center(ctx, ctx->fx.atlas.texture, ctx->fx_src[APP_RENDER_FX_SHADOW], cx + 2.0f,
                  cy + 3.0f, sw, sh, false, rot, r_color(255, 255, 255, r_a8(alpha)));
}

static void draw_shadows(render_ctx_t *ctx, app_game_handle_t game, float t) {
    uint32_t np = app_game_petal_count(game);
    if (np > APP_RENDER_MAX_PETALS) np = APP_RENDER_MAX_PETALS;
    for (uint32_t i = 0; i < np; ++i) {
        app_particle_draw_t st;
        if (!app_game_eval_petal_at(game, i, t, &st)) continue;
        float z = st.z;
        float env = shadow_env(z) * st.sha;
        if (env <= 0.01f) continue;
        float sa = 0.52f * env;
        draw_shadow(ctx, st.X + 1.5f + 0.30f * z, st.Y + 2.5f + 0.34f * z,
                    st.shadow_w * (1.0f + 0.0022f * z), st.shadow_rot, sa);
    }
    uint32_t nc = app_game_confetti_count(game);
    if (nc > APP_RENDER_MAX_CONFETTI) nc = APP_RENDER_MAX_CONFETTI;
    for (uint32_t i = 0; i < nc; ++i) {
        app_particle_draw_t st;
        if (!app_game_eval_confetti_at(game, i, t, &st)) continue;
        float z = st.z;
        float env = shadow_env(z) * st.sha;
        if (env <= 0.01f) continue;
        float sa = 0.40f * env;
        draw_shadow(ctx, st.X + 1.5f + 0.30f * z, st.Y + 2.5f + 0.34f * z,
                    st.shadow_w * (1.0f + 0.0022f * z), 0.0f, sa);
    }
}

void render_draw_sway_petals(render_ctx_t *ctx, app_game_handle_t game, float t,
                             uint32_t seg_count) {
    if (ctx && ctx->fast && !ctx->coverage_mode) {
        render_fast_prepare_sway_petals(ctx, game);
    }
    uint32_t np = app_game_sway_petal_count(game);
    if (np > APP_RENDER_MAX_SWAY_PETALS) np = APP_RENDER_MAX_SWAY_PETALS;
    app_sway_petal_t petals[APP_RENDER_MAX_SWAY_PETALS];
    uint32_t have = 0;
    for (uint32_t i = 0; i < np; ++i) {
        if (app_game_sway_petal_at(game, i, &petals[i])) have++;
    }
    static const float ghost_dt[2] = {0.06f, 0.12f};
    static const float ghost_am[2] = {0.28f, 0.14f};
    if (seg_count > APP_RENDER_MAX_SWAY_SEGMENTS) seg_count = APP_RENDER_MAX_SWAY_SEGMENTS;
    for (uint32_t si = 0; si < seg_count; ++si) {
        const app_sway_segment_t *seg = &ctx->segments[si];
        float fade_start = si == 0 ? seg->seq_start : seg->t0 - 0.15f;
        if (seg->axis == (uint8_t)APP_SWAY_UP_DOWN) {
            if (t < seg->t0 - 0.05f || t >= seg->t1 + 0.05f) continue;
            float a = b_smooth((t - fade_start) / 0.18f) *
                      (1.0f - b_smooth((t - seg->t1) / 0.18f));
            for (uint32_t i = 0; i < have; ++i) {
                const app_sway_petal_t *p = &petals[i];
                float dy = 16.0f * sinf(R_TWO_PI * (t - seg->t0) / 1.2f + p->ph);
                float alpha = t < seg->t1 ? a : a * (1.0f - b_clamp01((t - seg->t1) / 0.2f));
                if (alpha <= 0.01f) continue;
                for (int k = 0; k < 2; ++k) {
                    float dy2 = 16.0f *
                                sinf(R_TWO_PI * (t - ghost_dt[k] - seg->t0) / 1.2f + p->ph);
                    render_draw_petal(ctx, p->pv, p->w, p->x, p->y + dy2, p->rot + 2.0f,
                                      p->flip != 0, false, 1.0f, alpha * ghost_am[k],
                                      p->tint);
                }
                render_draw_petal(ctx, p->pv, p->w, p->x, p->y + dy, p->rot, p->flip != 0,
                                  false, 1.0f, alpha * 0.9f, p->tint);
            }
        } else {
            if (t < seg->t0 - 0.15f || t > seg->t1 + 0.25f) continue;
            float a = b_smooth((t - (seg->t0 - 0.15f)) / 0.18f) *
                      (1.0f - b_smooth((t - seg->t1) / 0.18f));
            if (a <= 0.01f) continue;
            for (uint32_t i = 0; i < have; ++i) {
                const app_sway_petal_t *p = &petals[i];
                float dx = 18.0f * sinf(R_TWO_PI * (t - seg->t0) / 1.2f + p->ph);
                float yy = p->y - 16.0f;
                float rot = p->rot + ((i % 2 == 0) ? 14.0f : -14.0f);
                for (int k = 0; k < 2; ++k) {
                    float dx2 = 18.0f *
                                sinf(R_TWO_PI * (t - ghost_dt[k] - seg->t0) / 1.2f + p->ph);
                    render_draw_petal(ctx, p->pv, p->w, p->x + dx2, yy, rot - 4.0f,
                                      p->flip != 0, false, 1.0f, a * ghost_am[k], p->tint);
                }
                render_draw_petal(ctx, p->pv, p->w, p->x + dx, yy, rot, p->flip != 0, false,
                                  1.0f, a * 0.9f, p->tint);
            }
        }
    }
}

void render_draw_burst_layer(render_ctx_t *ctx, app_game_handle_t game,
                             const app_game_snapshot_t *snap, bool shadows, bool stage) {
    if (!snap || !snap->active) return;
    const app_flower_timeline_t *tl = &app_game_flower_info(game)->timeline;
    float t = snap->design_t;
    if (t < tl->wake) return;
    /* Rest plate already contains the settled texture passes; suppressed
     * blits produce no pixels or stats, so skip the texture-only particle
     * passes entirely while live confetti primitives still run. */
    const bool suppressed = render_fast_blit_suppressed(ctx);
    if (stage && !suppressed) draw_poppers(ctx, t, tl);
    draw_streaks(ctx, t, tl->fire);
    if (shadows && !suppressed) draw_shadows(ctx, game, t);
    draw_confetti_pass(ctx, game, t, false);
    render_fast_note_pre_petals(ctx);
    if (!suppressed) draw_petals(ctx, game, t);
    draw_confetti_pass(ctx, game, t, true);
    draw_puffs(ctx, t, tl->fire, snap->has_shake2, snap->t_shake2);
}
