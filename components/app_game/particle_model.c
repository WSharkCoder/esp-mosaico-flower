// SPDX-License-Identifier: Apache-2.0
/* Analytic particle motion shared by Host and device: pure functions of the
 * baked particle tables and design time. No allocation, no globals, no I/O. */
#include <math.h>
#include <string.h>
#include "private/model_internal.h"

#define APP_PI 3.14159265358979323846f
#define APP_TWO_PI 6.28318530717958647692f
#define APP_HCAM 520.0f
#define APP_PCX 240.0f
#define APP_PCY 240.0f

static inline void proj3(float X, float Y, float z, float *sx, float *sy, float *s) {
    float k = APP_HCAM / (APP_HCAM - z);
    *sx = APP_PCX + (X - APP_PCX) * k;
    *sy = APP_PCY + (Y - APP_PCY) * k;
    *s = k;
}

static inline float edge_fade(float sx, float sy, float margin) {
    float e = sx + 24.0f;
    float v = sy + 24.0f;
    if (v < e) e = v;
    v = 504.0f - sx;
    if (v < e) e = v;
    v = 504.0f - sy;
    if (v < e) e = v;
    if (e <= 0.0f) return 0.0f;
    if (e < margin) return e / margin;
    return 1.0f;
}

static bool blow3_state(const app_particle_t *p, float tau, app_particle_motion_t *out) {
    const float rx = p->rx;
    const float ry = p->ry;
    const float rrot = p->rot_rest + p->slide_rot;
    const bool petal = p->kind == 0;
    if (tau < 0.0f) tau = 0.0f;
    if (tau <= 0.0f) {
        memset(out, 0, sizeof(*out));
        out->mode = APP_PARTICLE_MODE_REST;
        out->x = rx;
        out->y = ry;
        out->rot = rrot;
        out->flip = (p->flags & APP_PARTICLE_FLAG_FLIP) != 0;
        out->sq = p->sq_rest;
        out->alpha = p->alpha;
        out->shade = 1.0f;
        out->s = 1.0f;
        out->X = rx;
        out->Y = ry;
        out->sha = 1.0f;
        return true;
    }
    const float g = p->bg, ku = p->bku, kf = p->bkf, kx = p->bkx;
    const float vz0 = p->bvz;
    const float vt_r = g / ku;
    const float ta = logf(1.0f + vz0 / vt_r) / ku;
    const float R = vz0 / ku - vt_r * ta;
    float z;
    if (tau <= ta) {
        float e = expf(-ku * tau);
        z = (vz0 + vt_r) / ku * (1.0f - e) - vt_r * tau;
    } else {
        float tfb = tau - ta;
        float vt_f = g / kf;
        float e = expf(-kf * tfb);
        z = R - (vt_f * tfb - (vt_f / kf) * (1.0f - e));
    }
    float d = (p->bh / kx) * (1.0f - expf(-kx * tau));
    float X = rx + p->bux * d;
    float Y = ry + p->buy * d;
    float env = app_smooth(app_clamp01(tau / 0.10f));
    float fl = sinf(APP_TWO_PI * tau / p->bfl_per + p->bfl_ph);
    float foff = p->bfl_a * fl * env;
    X += -p->buy * foff;
    Y += p->bux * foff;
    if (z < -4.0f) return false;
    float zz = z < 0.0f ? 0.0f : z;
    float sx, sy, s;
    proj3(X, Y, zz, &sx, &sy, &s);
    float rot = rrot + p->bspin * tau;
    float phi = p->bfl_ph + p->bflip * tau;
    float cs = cosf(phi);
    float tum = fabsf(cs);
    float sq = p->bsq_min + (1.0f - p->bsq_min) * tum;
    bool flip = petal ? (((p->flags & APP_PARTICLE_FLAG_FLIP) != 0) ^ (cs < 0.0f)) : false;
    float shade = petal ? 1.0f : 0.76f + 0.24f * tum;
    float alpha = p->alpha;
    float ef = edge_fade(sx, sy, 30.0f);
    if (ef <= 0.0f) return false;
    alpha *= ef;

    memset(out, 0, sizeof(*out));
    out->mode = APP_PARTICLE_MODE_FLY;
    out->flip = flip;
    out->back = false; /* reference blow state has no back-face key */
    out->x = sx;
    out->y = sy;
    out->rot = rot;
    out->sq = sq;
    out->alpha = alpha;
    out->shade = shade;
    out->bright = 0.0f;
    out->s = s;
    out->z = zz;
    out->X = X;
    out->Y = Y;
    out->sha = 1.0f - app_smooth(app_clamp01(tau / 0.12f));
    out->tau = tau;
    return true;
}

bool app_game_particle_motion(const app_particle_t *p, const app_flower_timeline_t *tl,
                              bool has_shake2, float t_shake2, float t,
                              app_particle_motion_t *out) {
    const bool land = (p->flags & APP_PARTICLE_FLAG_LAND) != 0;
    const bool petal = p->kind == 0;
    if (land && has_shake2) {
        /* Hard contract: every scattered item is gone before the scatter
         * deadline; the reference's last visible frame (6.172 s) is clipped. */
        if (t - t_shake2 >= tl->scatter_done) return false;
        float tb = t_shake2 + p->bdelay;
        if (t >= tb) return blow3_state(p, t - tb, out);
    }
    float u = t - p->t0;
    if (u < 0.0f) return false;
    if (!land && u > p->t_vis_exit) return false;

    if (land) {
        const float t_land = p->t_land;
        if (u >= t_land) {
            float tau = u - t_land;
            memset(out, 0, sizeof(*out));
            if (petal) {
                float rk = tau < 0.75f ? expf(-tau / p->rock_tau) : 0.0f;
                float sqb, hz = 0.0f;
                if (tau < 0.10f) {
                    sqb = 1.0f - 0.20f * sinf(APP_PI * tau / 0.10f);
                } else if (tau < 0.26f) {
                    float t2 = (tau - 0.10f) / 0.16f;
                    sqb = 1.0f - 0.07f * sinf(APP_PI * t2);
                    hz = p->hop * sinf(APP_PI * t2);
                } else {
                    sqb = 1.0f;
                }
                float sd = p->slide_d;
                float sf = sd > 0.0f ? (1.0f - expf(-tau / p->slide_tau)) : 0.0f;
                float px = p->tx + p->sdx * sd * sf;
                float py = p->ty + p->sdy * sd * sf;
                float rot = p->rot_rest + p->slide_rot * sf;
                if (rk > 0.004f) {
                    rot += p->rock_a * sinf(APP_TWO_PI * tau / p->rock_p + p->flip_ph) * rk;
                }
                float sx, sy, s;
                proj3(px, py, hz, &sx, &sy, &s);
                out->mode = APP_PARTICLE_MODE_REST;
                out->flip = (p->flags & APP_PARTICLE_FLAG_FLIP) != 0;
                out->back = false;
                out->x = sx;
                out->y = sy;
                out->rot = rot;
                out->sq = sqb * p->sq_rest;
                out->alpha = 1.0f;
                out->shade = 1.0f;
                out->bright = 0.0f;
                out->s = s;
                out->z = hz;
                out->X = px;
                out->Y = py;
                out->sha = app_smooth(app_clamp01(tau / 0.12f));
                out->tau = tau;
            } else {
                float sq = tau < 0.09f ? 1.0f - 0.32f * sinf(APP_PI * tau / 0.09f) : 1.0f;
                float shim = 1.0f + 0.05f * sinf(tau * p->twinkle + p->flip_ph);
                float sx, sy, s;
                proj3(p->tx, p->ty, 0.0f, &sx, &sy, &s);
                out->mode = APP_PARTICLE_MODE_REST;
                out->x = sx;
                out->y = sy;
                out->rot = p->rot_rest;
                out->flip = false;
                out->back = false;
                out->sq = sq;
                float a = p->alpha * shim;
                out->alpha = a > 1.0f ? 1.0f : a;
                out->shade = 1.0f;
                out->bright = 0.0f;
                out->s = 1.0f;
                out->z = 0.0f;
                out->X = p->tx;
                out->Y = p->ty;
                out->sha = app_smooth(app_clamp01(tau / 0.10f));
                out->tau = tau;
            }
            return true;
        }

        /* ---- flight to landing ---- */
        float kx = p->kx;
        float d = (p->vh / kx) * (1.0f - expf(-kx * u));
        float X = p->x0 + p->ux * d;
        float Y = p->y0 + p->uy * d;
        float z;
        if (u <= p->ta) {
            float vt_r = p->g / p->ku;
            float e = expf(-p->ku * u);
            z = (p->vz0 + vt_r) / p->ku * (1.0f - e) - vt_r * u;
        } else {
            float tf = u - p->ta;
            float vt_f = p->g / p->kf;
            float e = expf(-p->kf * tf);
            z = p->R - (vt_f * tf - (vt_f / p->kf) * (1.0f - e));
        }
        z += p->z0;
        float rem = z;
        if (rem >= 0.0f && rem < p->cush_r) {
            float k = rem / p->cush_r;
            z = rem * (p->cush_k + (1.0f - p->cush_k) * powf(k, 1.6f));
        }
        float env = p->vz0 > 0.0f
                        ? app_smooth(app_clamp01((u - p->ta) / 0.30f))
                        : app_smooth(app_clamp01(u / 0.30f));
        env *= 1.0f - app_smooth(app_clamp01((u - (t_land - 0.34f)) / 0.34f));
        float fl = sinf(APP_TWO_PI * u / p->fl_per + p->fl_ph);
        float foff = p->fl_amp * fl * env;
        X += -p->uy * foff;
        Y += p->ux * foff;
        float sx, sy, s;
        proj3(X, Y, z, &sx, &sy, &s);
        float rot_fly = p->rot0 + p->spin * u;
        float we = app_smooth(app_clamp01((u - (t_land - 0.50f)) / 0.50f));
        float rot = app_lerp(rot_fly, p->rot_rest + p->slide_rot * 0.35f, we) +
                    p->rot_wob * sinf(APP_TWO_PI * u / p->fl_per + p->fl_ph + 1.3f) * env;
        float e_flat = 1.0f - app_smooth(app_clamp01((u - (t_land - 0.20f)) / 0.20f));
        float rock = sinf(APP_TWO_PI * u / (p->fl_per * 0.55f) + p->fl_ph + 1.1f) * env;
        float phi = (p->flip_ph + p->flip_rate * u + 0.50f * rock) * e_flat;
        float cs = cosf(phi);
        float tum = fabsf(cs);
        float sq = app_lerp(1.0f, p->sq_min + (1.0f - p->sq_min) * tum, e_flat);
        bool flip = petal ? (((p->flags & APP_PARTICLE_FLAG_FLIP) != 0) ^ (cs < 0.0f)) : false;
        bool back = (cs < 0.0f) && petal;
        float shade = petal ? 1.0f : app_lerp(1.0f, 0.76f + 0.24f * tum, e_flat);
        float alpha = p->alpha * app_smooth(app_clamp01(u / 0.035f));

        memset(out, 0, sizeof(*out));
        out->mode = APP_PARTICLE_MODE_FLY;
        out->flip = flip;
        out->back = back;
        out->x = sx;
        out->y = sy;
        out->rot = rot;
        out->sq = sq;
        out->alpha = alpha;
        out->shade = shade;
        out->bright = 0.0f;
        out->s = s;
        out->z = z;
        out->X = X;
        out->Y = Y;
        out->sha = 1.0f;
        out->tau = u;
        return true;
    }

    /* ---- exit (non-landing) flight ---- */
    float kx = p->kx;
    float d = (p->vh / kx) * (1.0f - expf(-kx * u));
    float X = p->x0 + p->ux * d;
    float Y = p->y0 + p->uy * d;
    float z;
    if (u <= p->ta) {
        float vt_r = p->g / p->ku;
        float e = expf(-p->ku * u);
        z = (p->vz0 + vt_r) / p->ku * (1.0f - e) - vt_r * u;
    } else {
        float tf = u - p->ta;
        float vt_f = p->g / p->kf;
        float e = expf(-p->kf * tf);
        z = p->R - (vt_f * tf - (vt_f / p->kf) * (1.0f - e));
    }
    z += p->z0;
    if (z < 0.0f) return false;
    float env = p->vz0 > 0.0f
                    ? app_smooth(app_clamp01((u - p->ta) / 0.30f))
                    : app_smooth(app_clamp01(u / 0.30f));
    float fl = sinf(APP_TWO_PI * u / p->fl_per + p->fl_ph);
    float foff = p->fl_amp * fl * env;
    X += -p->uy * foff;
    Y += p->ux * foff;
    float sx, sy, s;
    proj3(X, Y, z, &sx, &sy, &s);
    float rot_fly = p->rot0 + p->spin * u;
    float rot = rot_fly + p->rot_wob * fl * env * 0.6f;
    float e_flat = 1.0f;
    float rock = sinf(APP_TWO_PI * u / (p->fl_per * 0.55f) + p->fl_ph + 1.1f) * env;
    float phi = (p->flip_ph + p->flip_rate * u + 0.50f * rock) * e_flat;
    float cs = cosf(phi);
    float tum = fabsf(cs);
    float sq = app_lerp(1.0f, p->sq_min + (1.0f - p->sq_min) * tum, e_flat);
    bool flip = petal ? (((p->flags & APP_PARTICLE_FLAG_FLIP) != 0) ^ (cs < 0.0f)) : false;
    bool back = (cs < 0.0f) && petal;
    float shade = petal ? 1.0f : app_lerp(1.0f, 0.76f + 0.24f * tum, e_flat);
    float alpha = p->alpha * app_smooth(app_clamp01(u / 0.035f));
    float ef = edge_fade(sx, sy, 34.0f);
    if (ef <= 0.0f) return false;
    alpha *= ef;

    memset(out, 0, sizeof(*out));
    out->mode = APP_PARTICLE_MODE_FLY;
    out->flip = flip;
    out->back = back;
    out->x = sx;
    out->y = sy;
    out->rot = rot;
    out->sq = sq;
    out->alpha = alpha;
    out->shade = shade;
    out->bright = 0.0f;
    out->s = s;
    out->z = z;
    out->X = X;
    out->Y = Y;
    out->sha = 1.0f;
    out->tau = u;
    return true;
}

uint32_t app_game_petal_total(const app_flower_data_t *flower) {
    return flower->exit_petal_count + flower->land_petal_count + flower->drift_petal_count;
}

uint32_t app_game_confetti_total(const app_flower_data_t *flower) {
    return flower->exit_confetti_count + flower->land_confetti_count;
}

const app_particle_t *app_game_petal_particle(const app_flower_data_t *flower, uint32_t index) {
    uint32_t n = flower->exit_petal_count;
    if (index < n) return &flower->exit_petals[index];
    index -= n;
    n = flower->land_petal_count;
    if (index < n) return &flower->land_petals[index];
    index -= n;
    if (index < flower->drift_petal_count) return &flower->drift_petals[index];
    return NULL;
}

const app_particle_t *app_game_confetti_particle(const app_flower_data_t *flower, uint32_t index) {
    uint32_t n = flower->exit_confetti_count;
    if (index < n) return &flower->exit_confetti[index];
    index -= n;
    if (index < flower->land_confetti_count) return &flower->land_confetti[index];
    return NULL;
}

static void fill_draw(const app_particle_t *p, const app_particle_motion_t *m,
                      app_particle_draw_t *out) {
    out->kind = p->kind;
    out->ckind = p->ckind;
    out->flags = p->flags;
    out->category = p->category;
    out->mode = m->mode;
    out->pv = p->pv;
    memcpy(out->tint, p->tint, sizeof(out->tint));
    memcpy(out->col, p->col, sizeof(out->col));
    out->flip = m->flip;
    out->back = m->back;
    out->x = m->x;
    out->y = m->y;
    out->rot = m->rot;
    out->sq = m->sq;
    out->alpha = m->alpha;
    out->shade = m->shade;
    out->bright = m->bright;
    out->s = m->s;
    out->z = m->z;
    out->X = m->X;
    out->Y = m->Y;
    out->sha = m->sha;
    out->tau = m->tau;
    out->w = p->w * m->s;
    out->h = p->h * m->s;
    out->shadow_w = p->shadow_w;
    out->shadow_rot = m->mode == APP_PARTICLE_MODE_REST ? m->rot : p->rot0;
}

bool app_game_eval_petal_core(const app_flower_data_t *flower,
                              const app_flower_timeline_t *tl, bool has_shake2,
                              float t_shake2, uint32_t index, float t,
                              app_particle_draw_t *out) {
    const app_particle_t *p = app_game_petal_particle(flower, index);
    if (!p || !out) return false;
    app_particle_motion_t m;
    if (!app_game_particle_motion(p, tl, has_shake2, t_shake2, t, &m)) return false;
    fill_draw(p, &m, out);
    return true;
}

bool app_game_eval_confetti_core(const app_flower_data_t *flower,
                                 const app_flower_timeline_t *tl, bool has_shake2,
                                 float t_shake2, uint32_t index, float t,
                                 app_particle_draw_t *out) {
    const app_particle_t *p = app_game_confetti_particle(flower, index);
    if (!p || !out) return false;
    app_particle_motion_t m;
    if (!app_game_particle_motion(p, tl, has_shake2, t_shake2, t, &m)) return false;
    fill_draw(p, &m, out);
    return true;
}
