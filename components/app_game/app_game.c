// SPDX-License-Identifier: Apache-2.0
/* Shared game model: OFF/lifecycle state machine, gesture acceptance, IMU
 * gesture detection, phase/timing report, diagnostics and statistics.
 * Pure C, single-owner, no allocation after create, no hardware access. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "private/model_internal.h"

#define APP_PI 3.14159265358979323846f
#define APP_TWO_PI 6.28318530717958647692f

/* IMU gesture detector thresholds (g units, tuned for BMI270 ~50 Hz).
 * OFF wake and active shake #2 share the same 0.30 g entry gate; active
 * shake still relies on the gesture timeline to only accept the
 * post-land_deadline shake, so ordinary handling is filtered there. */
#define APP_IMU_WAKE_ON 0.30f
#define APP_IMU_SHAKE_ON 0.30f
#define APP_IMU_SHAKE_OFF 0.17f
#define APP_IMU_SWAY_ON 0.17f
#define APP_IMU_SWAY_OFF 0.08f
#define APP_IMU_QUIET_FOLLOW 0.06f
#define APP_IMU_BASELINE_ALPHA 0.05f
#define APP_GESTURE_EPSILON 1e-5f
#define APP_SWAY_MIN_SPACING 0.05f

struct app_game {
    app_game_config_t config;
    const app_flower_data_t *flower;
    uint32_t tick;
    int32_t pointer_x;
    int32_t pointer_y;
    bool pointer_down;
    bool paused;
    bool active;
    double design_t;
    bool has_shake2;
    float t_shake2;
    bool has_tap;
    float t_tap;
    int32_t tap_x;
    int32_t tap_y;
    float first_sway_t;
    uint32_t sway_count;
    app_sway_event_t sway[APP_MAX_SWAY_EVENTS];
    bool imu_init;
    float imu_base[3];
    bool imu_shake_latched;
    bool imu_sway_latched;
};

static const app_flower_timeline_t *timeline_of(const struct app_game *g) {
    return &g->flower->info.timeline;
}

static float hero_alpha_at(const struct app_game *g, float t) {
    const app_flower_timeline_t *tl = timeline_of(g);
    if (!g->active || t < tl->reveal) return 0.0f;
    return app_smooth(app_clamp01((t - tl->reveal) / tl->reveal_dur));
}

static float sway_last_end(const struct app_game *g) {
    if (g->sway_count == 0) return -1.0f;
    return g->sway[g->sway_count - 1].t + timeline_of(g)->sway_dur;
}

static float sway_seq_end(const struct app_game *g) {
    return sway_last_end(g);
}

static float text_alpha_at(const struct app_game *g, float t) {
    const app_flower_timeline_t *tl = timeline_of(g);
    if (!g->has_tap) return 0.0f;
    float tk = app_smooth(app_clamp01((t - g->t_tap - 0.22f) / 0.42f));
    float k_out = app_smooth(app_clamp01((t - (g->t_tap + tl->text_fade_off)) / 0.26f));
    return tk * (1.0f - k_out);
}

static app_phase_t phase_at(const struct app_game *g, float t) {
    const app_flower_timeline_t *tl = timeline_of(g);
    if (!g->active) return APP_PHASE_OFF;
    if (g->has_tap) {
        float dt = t - g->t_tap;
        if (dt >= tl->dark_in_off) return APP_PHASE_DARK;
        if (dt >= tl->text_fade_off) return APP_PHASE_TEXT_FADE;
        return APP_PHASE_TAP_TEXT;
    }
    if (g->has_shake2) {
        float ts = t - g->t_shake2;
        if (ts < tl->scatter_done) return APP_PHASE_SCATTER;
        if (g->sway_count > 0 && t >= g->first_sway_t) {
            float last_end = sway_last_end(g);
            float settle_end = last_end + tl->sway_settle;
            if (t >= settle_end) return APP_PHASE_SWAY_READY;
            if (t >= last_end) return APP_PHASE_SWAY_SETTLE;
            for (uint32_t i = 0; i < g->sway_count; i++) {
                float seg_end = (i + 1 < g->sway_count) ? g->sway[i + 1].t : last_end;
                if (t < seg_end) {
                    return g->sway[i].axis == (uint8_t)APP_SWAY_UP_DOWN
                               ? APP_PHASE_SWAY_UP_DOWN
                               : APP_PHASE_SWAY_LEFT_RIGHT;
                }
            }
            return APP_PHASE_SWAY_READY;
        }
        return APP_PHASE_SWAY_READY;
    }
    if (t >= tl->land_deadline) return APP_PHASE_REST;
    if (t >= tl->reveal) return APP_PHASE_REVEAL;
    if (t >= tl->fire + APP_FIRE_BURST_FRAMES) return APP_PHASE_BURST;
    if (t >= tl->fire) return APP_PHASE_FIRE;
    if (t >= tl->fire - tl->charge_dur) return APP_PHASE_CHARGE;
    return APP_PHASE_SHOW;
}

static void clear_timeline(struct app_game *g) {
    g->active = false;
    g->design_t = 0.0;
    g->has_shake2 = false;
    g->t_shake2 = -1.0f;
    g->has_tap = false;
    g->t_tap = -1.0f;
    g->tap_x = 0;
    g->tap_y = 0;
    g->first_sway_t = -1.0f;
    g->sway_count = 0;
    memset(g->sway, 0, sizeof(g->sway));
}

static void clamp_pointer(const struct app_game *g, int32_t *x, int32_t *y) {
    if (*x < 0) *x = 0;
    if (*x >= (int32_t)g->config.width) *x = (int32_t)g->config.width - 1;
    if (*y < 0) *y = 0;
    if (*y >= (int32_t)g->config.height) *y = (int32_t)g->config.height - 1;
}

app_game_err_t app_game_create(const app_game_config_t *config, app_game_handle_t *out_handle) {
    if (!config || !out_handle) return APP_GAME_INVALID_ARGUMENT;
    *out_handle = NULL;
    if (config->width == 0 || config->height == 0) return APP_GAME_INVALID_ARGUMENT;
    struct app_game *g = (struct app_game *)calloc(1, sizeof(*g));
    if (!g) return APP_GAME_NO_MEMORY;
    g->config = *config;
    g->flower = app_game_flower_data_default();
    g->t_shake2 = -1.0f;
    g->t_tap = -1.0f;
    g->first_sway_t = -1.0f;
    *out_handle = g;
    return APP_GAME_OK;
}

void app_game_destroy(app_game_handle_t *handle) {
    if (!handle || !*handle) return;
    free(*handle);
    *handle = NULL;
}

void app_game_reset(app_game_handle_t handle) {
    if (!handle) return;
    clear_timeline(handle);
    handle->tick = 0;
    handle->pointer_x = 0;
    handle->pointer_y = 0;
    handle->pointer_down = false;
    handle->paused = false;
    handle->imu_init = false;
    handle->imu_shake_latched = false;
    handle->imu_sway_latched = false;
    memset(handle->imu_base, 0, sizeof(handle->imu_base));
}

void app_game_set_paused(app_game_handle_t handle, bool paused) {
    if (!handle) return;
    handle->paused = paused;
}

bool app_game_gesture_shake(app_game_handle_t handle) {
    if (!handle) return false;
    const app_flower_timeline_t *tl = timeline_of(handle);
    if (!handle->active) {
        clear_timeline(handle);
        handle->active = true;
        handle->design_t = (double)tl->wake;
        return true;
    }
    if (handle->has_tap || handle->has_shake2) return false;
    if ((double)handle->design_t + APP_GESTURE_EPSILON < (double)tl->land_deadline) return false;
    handle->has_shake2 = true;
    handle->t_shake2 = (float)handle->design_t;
    return true;
}

static bool post_scatter_ready(const struct app_game *g, float t) {
    const app_flower_timeline_t *tl = timeline_of(g);
    if (!g->active || !g->has_shake2) return false;
    return (double)t + APP_GESTURE_EPSILON >= (double)g->t_shake2 + (double)tl->scatter_done;
}

bool app_game_gesture_sway(app_game_handle_t handle, app_sway_axis_t axis) {
    if (!handle) return false;
    if (axis != APP_SWAY_UP_DOWN && axis != APP_SWAY_LEFT_RIGHT) return false;
    float now = (float)handle->design_t;
    if (!post_scatter_ready(handle, now) || handle->has_tap) return false;
    const app_flower_timeline_t *tl = timeline_of(handle);
    if (handle->sway_count > 0) {
        float last_t = handle->sway[handle->sway_count - 1].t;
        float last_end = last_t + tl->sway_dur;
        if (now > last_end + tl->sway_settle + APP_GESTURE_EPSILON) {
            /* Previous sequence finished settling: start a fresh sequence. */
            handle->sway_count = 0;
            handle->first_sway_t = now;
        } else {
            if (now - last_t < APP_SWAY_MIN_SPACING) return false;
            if (now < last_end && handle->sway[handle->sway_count - 1].axis == (uint8_t)axis) {
                return false; /* same axis while its segment still runs */
            }
            if (handle->sway_count >= APP_MAX_SWAY_EVENTS) return false;
        }
    } else {
        handle->first_sway_t = now;
    }
    handle->sway[handle->sway_count].axis = (uint8_t)axis;
    handle->sway[handle->sway_count].t = now;
    handle->sway_count++;
    return true;
}

bool app_game_gesture_tap(app_game_handle_t handle, int32_t x, int32_t y) {
    if (!handle) return false;
    float now = (float)handle->design_t;
    if (!post_scatter_ready(handle, now) || handle->has_tap) return false;
    clamp_pointer(handle, &x, &y);
    handle->has_tap = true;
    handle->t_tap = now;
    handle->tap_x = x;
    handle->tap_y = y;
    return true;
}

void app_game_set_pointer(app_game_handle_t handle, int32_t x, int32_t y, bool pressed) {
    if (!handle) return;
    clamp_pointer(handle, &x, &y);
    handle->pointer_x = x;
    handle->pointer_y = y;
    if (pressed && !handle->pointer_down) {
        (void)app_game_gesture_tap(handle, x, y);
    }
    handle->pointer_down = pressed;
}

bool app_game_imu_sample(app_game_handle_t handle, float ax, float ay, float az) {
    if (!handle) return false;
    if (!isfinite(ax) || !isfinite(ay) || !isfinite(az)) return false;
    if (!handle->imu_init) {
        handle->imu_base[0] = ax;
        handle->imu_base[1] = ay;
        handle->imu_base[2] = az;
        handle->imu_init = true;
        return false;
    }
    float sample[3] = {ax, ay, az};
    float dx = ax - handle->imu_base[0];
    float dy = ay - handle->imu_base[1];
    float dz = az - handle->imu_base[2];
    float mag = sqrtf(dx * dx + dy * dy + dz * dz);
    float adx = fabsf(dx), ady = fabsf(dy), adz = fabsf(dz);
    float dev = adx > ady ? adx : ady;
    if (adz > dev) dev = adz;

    if (handle->imu_shake_latched && mag < APP_IMU_SHAKE_OFF) handle->imu_shake_latched = false;
    if (handle->imu_sway_latched && dev < APP_IMU_SWAY_OFF) handle->imu_sway_latched = false;

    /* OFF wake and active shake #2 share the same entry gate; while
     * active, gesture_shake() only accepts the post-land_deadline shake. */
    const float shake_on =
        handle->active ? APP_IMU_SHAKE_ON : APP_IMU_WAKE_ON;
    bool fired = false;
    if (mag > shake_on && !handle->imu_shake_latched) {
        /* A spike must not also be classified as a tilt; rearm sway only
         * after the signal returns near the baseline. Latch shake only when
         * the gesture is actually accepted so a rejected pre-rest peak can
         * fire as soon as the rest deadline passes. */
        handle->imu_sway_latched = true;
        if (app_game_gesture_shake(handle)) {
            handle->imu_shake_latched = true;
            fired = true;
        }
    } else if (!handle->imu_shake_latched && !handle->imu_sway_latched &&
               dev > APP_IMU_SWAY_ON) {
        app_sway_axis_t axis = ady >= adx ? APP_SWAY_UP_DOWN : APP_SWAY_LEFT_RIGHT;
        /* Latch only on acceptance: a tilt held during scatter (or a repeated
         * same-axis tilt during its segment) stays armed and fires on the next
         * sample once the model accepts it, instead of being swallowed until
         * the device returns to rest. */
        if (app_game_gesture_sway(handle, axis)) {
            handle->imu_sway_latched = true;
            fired = true;
        }
    }

    /* Track gravity slowly while quiet so orientation drifts don't accumulate
     * into phantom gestures. */
    if (dev < APP_IMU_QUIET_FOLLOW) {
        for (int i = 0; i < 3; i++) {
            handle->imu_base[i] += APP_IMU_BASELINE_ALPHA * (sample[i] - handle->imu_base[i]);
        }
    }
    return fired;
}

void app_game_update(app_game_handle_t handle) {
    if (!handle || handle->paused) return;
    handle->tick++;
    if (!handle->active) return;
    handle->design_t += APP_GAME_TICK_DT;
    const app_flower_timeline_t *tl = timeline_of(handle);
    if (handle->has_tap) {
        double off = (double)handle->t_tap + (double)tl->loop_off;
        if (handle->design_t + 1e-9 >= off) {
            clear_timeline(handle);
        }
    }
}

app_game_snapshot_t app_game_read(app_game_handle_t handle) {
    app_game_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    if (!handle) return snap;
    const app_flower_timeline_t *tl = timeline_of(handle);
    float t = handle->active ? (float)handle->design_t : 0.0f;
    snap.tick = handle->tick;
    snap.pointer_x = handle->pointer_x;
    snap.pointer_y = handle->pointer_y;
    snap.pointer_down = handle->pointer_down;
    snap.paused = handle->paused;
    snap.active = handle->active;
    snap.phase = phase_at(handle, t);
    snap.design_t = t;
    snap.hero_a = hero_alpha_at(handle, t);
    snap.has_shake2 = handle->has_shake2;
    snap.t_shake2 = handle->has_shake2 ? handle->t_shake2 : -1.0f;
    snap.scatter_done =
        handle->active && handle->has_shake2 && (t - handle->t_shake2) >= tl->scatter_done;
    snap.has_swayed = handle->sway_count > 0;
    snap.t_sway_ud = -1.0f;
    snap.t_sway_lr = -1.0f;
    for (uint32_t i = handle->sway_count; i > 0; i--) {
        const app_sway_event_t *ev = &handle->sway[i - 1];
        if (ev->axis == (uint8_t)APP_SWAY_UP_DOWN && snap.t_sway_ud < 0.0f) snap.t_sway_ud = ev->t;
        if (ev->axis == (uint8_t)APP_SWAY_LEFT_RIGHT && snap.t_sway_lr < 0.0f) snap.t_sway_lr = ev->t;
    }
    snap.first_sway_t = handle->first_sway_t;
    snap.sway_seq_end = sway_seq_end(handle);
    snap.has_tap = handle->has_tap;
    snap.t_tap = handle->has_tap ? handle->t_tap : -1.0f;
    snap.tap_x = handle->tap_x;
    snap.tap_y = handle->tap_y;
    snap.text_alpha = handle->has_tap ? text_alpha_at(handle, t) : 0.0f;
    return snap;
}

const char *app_game_phase_name(app_phase_t phase) {
    switch (phase) {
        case APP_PHASE_OFF: return "off";
        case APP_PHASE_SHOW: return "show";
        case APP_PHASE_CHARGE: return "charge";
        case APP_PHASE_FIRE: return "fire";
        case APP_PHASE_BURST: return "burst";
        case APP_PHASE_REVEAL: return "reveal";
        case APP_PHASE_REST: return "rest";
        case APP_PHASE_SCATTER: return "scatter";
        case APP_PHASE_SWAY_READY: return "sway_ready";
        case APP_PHASE_SWAY_UP_DOWN: return "sway_up_down";
        case APP_PHASE_SWAY_LEFT_RIGHT: return "sway_left_right";
        case APP_PHASE_SWAY_SETTLE: return "sway_settle";
        case APP_PHASE_TAP_TEXT: return "tap_text";
        case APP_PHASE_TEXT_FADE: return "text_fade";
        case APP_PHASE_DARK: return "dark";
    }
    return "unknown";
}

const app_flower_info_t *app_game_flower_info(app_game_handle_t handle) {
    if (!handle) return app_game_flower_default();
    return &handle->flower->info;
}

uint32_t app_game_petal_count(app_game_handle_t handle) {
    const app_flower_data_t *flower = handle ? handle->flower : app_game_flower_data_default();
    return app_game_petal_total(flower);
}

uint32_t app_game_confetti_count(app_game_handle_t handle) {
    const app_flower_data_t *flower = handle ? handle->flower : app_game_flower_data_default();
    return app_game_confetti_total(flower);
}

bool app_game_eval_petal_at(app_game_handle_t handle, uint32_t index, float t,
                            app_particle_draw_t *out) {
    if (!handle || !out) return false;
    return app_game_eval_petal_core(handle->flower, timeline_of(handle), handle->has_shake2,
                                    handle->t_shake2, index, t, out);
}

bool app_game_eval_confetti_at(app_game_handle_t handle, uint32_t index, float t,
                               app_particle_draw_t *out) {
    if (!handle || !out) return false;
    return app_game_eval_confetti_core(handle->flower, timeline_of(handle), handle->has_shake2,
                                       handle->t_shake2, index, t, out);
}

bool app_game_particle_info_at(app_game_handle_t handle, bool confetti, uint32_t index,
                               app_game_particle_info_t *out) {
    if (!handle || !out) return false;
    const app_particle_t *p = confetti ? app_game_confetti_particle(handle->flower, index)
                                       : app_game_petal_particle(handle->flower, index);
    if (!p) return false;
    out->kind = p->kind;
    out->ckind = p->ckind;
    out->pv = p->pv;
    out->flags = p->flags;
    out->category = p->category;
    memcpy(out->pg, p->pg, sizeof(out->pg));
    memcpy(out->tint, p->tint, sizeof(out->tint));
    memcpy(out->col, p->col, sizeof(out->col));
    out->w = p->w;
    out->h = p->h;
    out->t0 = p->t0;
    out->t_land = p->t_land;
    out->t_vis_exit = p->t_vis_exit;
    out->slide_d = p->slide_d;
    out->shadow_w = p->shadow_w;
    return true;
}

bool app_game_confetti_rest_params(app_game_handle_t handle, uint32_t index,
                                   float *alpha, float *twinkle, float *flip_ph,
                                   float *t0, float *t_land) {
    if (!handle) return false;
    const app_particle_t *p = app_game_confetti_particle(handle->flower, index);
    if (!p) return false;
    if (alpha) *alpha = p->alpha;
    if (twinkle) *twinkle = p->twinkle;
    if (flip_ph) *flip_ph = p->flip_ph;
    if (t0) *t0 = p->t0;
    if (t_land) *t_land = p->t_land;
    return true;
}

void app_game_eval_sway_at(app_game_handle_t handle, float t, app_sway_eval_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->echo_min_t = -1.0f;
    out->pose_cx = 240.0f;
    out->pose_cy = 240.0f;
    out->pose_size = 480.0f;
    out->pose_rot = 0.0f;
    if (!handle) return;
    const app_flower_timeline_t *tl = timeline_of(handle);
    out->echo_min_t = handle->first_sway_t;
    if (handle->sway_count == 0 || t < handle->first_sway_t) return;
    out->has_sway = true;
    out->sway_branch = true;
    float last_end = sway_last_end(handle);
    float settle_end = last_end + tl->sway_settle;
    out->echo_active = t < settle_end;
    if (t >= last_end) {
        float k = app_smooth(app_clamp01((t - last_end) / tl->sway_settle));
        out->pose_size = app_lerp(552.0f, 480.0f, k);
        out->pose_cy = app_lerp(232.0f, 240.0f, k);
        return;
    }
    uint32_t idx = handle->sway_count - 1;
    for (uint32_t i = 0; i < handle->sway_count; i++) {
        float seg_end = (i + 1 < handle->sway_count) ? handle->sway[i + 1].t : last_end;
        if (t >= handle->sway[i].t && t < seg_end) {
            idx = i;
            break;
        }
    }
    const app_sway_event_t *ev = &handle->sway[idx];
    float k = app_smooth(app_clamp01((t - handle->first_sway_t) / tl->sway_zoom));
    float phase = sinf(APP_TWO_PI * (t - ev->t) / tl->sway_dur);
    if (ev->axis == (uint8_t)APP_SWAY_UP_DOWN) {
        out->pose_size = app_lerp(480.0f, 552.0f, k);
        out->pose_cy = app_lerp(240.0f, 232.0f, k) - 15.0f * phase * k;
        out->pose_cx = 240.0f;
        out->pose_rot = 0.55f * phase * k;
    } else {
        out->pose_size = app_lerp(480.0f, 552.0f, k);
        out->pose_cy = app_lerp(240.0f, 232.0f, k);
        out->pose_cx = 240.0f - 13.0f * phase * k;
        out->pose_rot = -3.0f * phase * k;
    }
}

uint32_t app_game_sway_segments(app_game_handle_t handle, app_sway_segment_t *out,
                                uint32_t max_count) {
    if (!handle || !out || max_count == 0) return 0;
    const app_flower_timeline_t *tl = timeline_of(handle);
    float last_end = sway_last_end(handle);
    uint32_t n = handle->sway_count < max_count ? handle->sway_count : max_count;
    for (uint32_t i = 0; i < n; i++) {
        app_sway_segment_t *seg = &out[i];
        memset(seg, 0, sizeof(*seg));
        seg->axis = handle->sway[i].axis;
        seg->t0 = handle->sway[i].t;
        seg->t1 = (i + 1 < handle->sway_count) ? handle->sway[i + 1].t
                                               : handle->sway[i].t + tl->sway_dur;
        seg->seq_start = handle->first_sway_t;
        seg->seq_end = last_end;
        seg->seq_settle_end = last_end + tl->sway_settle;
    }
    return n;
}

uint32_t app_game_sway_petal_count(app_game_handle_t handle) {
    const app_flower_data_t *flower = handle ? handle->flower : app_game_flower_data_default();
    return flower->sway_petal_count;
}

bool app_game_sway_petal_at(app_game_handle_t handle, uint32_t index, app_sway_petal_t *out) {
    if (!handle || !out) return false;
    if (index >= handle->flower->sway_petal_count) return false;
    *out = handle->flower->sway_petals[index];
    return true;
}

static bool pg_equal(const uint8_t *a, const uint8_t *b) {
    return memcmp(a, b, 5) == 0;
}

static bool tint_equal(const uint8_t *a, const uint8_t *b) {
    return memcmp(a, b, 3) == 0;
}

void app_game_stats_at(app_game_handle_t handle, float t, app_game_stats_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!handle) return;
    const app_flower_data_t *flower = handle->flower;
    const app_flower_timeline_t *tl = timeline_of(handle);
    const uint32_t petals = app_game_petal_total(flower);
    const uint32_t confetti = app_game_confetti_total(flower);

    out->exit_petals = flower->exit_petal_count;
    out->land_petals = flower->land_petal_count;
    out->drift_petals = flower->drift_petal_count;
    out->exit_confetti = flower->exit_confetti_count;
    out->land_confetti = flower->land_confetti_count;
    out->petals_total = petals;
    out->confetti_total = confetti;
    out->sway_petals = flower->sway_petal_count;

    /* Static classification and uniqueness checks. */
    uint32_t bouquet = 0, skirt = 0, mouth = 0;
    float slide_min = 1e9f, slide_max = -1e9f;
    for (uint32_t i = 0; i < petals; i++) {
        const app_particle_t *p = app_game_petal_particle(flower, i);
        if (p->category == APP_PARTICLE_CAT_BOUQUET_PETAL) bouquet++;
        if (p->category == APP_PARTICLE_CAT_SKIRT_PETAL) skirt++;
        if (fabsf(p->z0 - APP_MOUTH_Z0) < 1e-3f) mouth++;
        uint32_t n = flower->exit_petal_count;
        if (i >= n && i < n + flower->land_petal_count) {
            float d = p->slide_d;
            if (d > 0.5f) {
                out->land_slide_petals++;
                if (d < slide_min) slide_min = d;
                if (d > slide_max) slide_max = d;
            }
        }
        if (i < flower->exit_petal_count) {
            float delay = p->t0 - tl->fire;
            float gone = p->t0 + p->t_vis_exit;
            if (gone > out->exit_petals_gone_time) out->exit_petals_gone_time = gone;
            if (delay >= 0.07f - 1e-4f && delay <= 0.45f + 1e-4f) {
                if (out->late_stream_petals == 0 || delay < out->late_stream_min_delay)
                    out->late_stream_min_delay = delay;
                if (out->late_stream_petals == 0 || delay > out->late_stream_max_delay)
                    out->late_stream_max_delay = delay;
                out->late_stream_petals++;
            }
        }
        bool dup_pg = false, dup_tint = false;
        for (uint32_t j = 0; j < i; j++) {
            const app_particle_t *q = app_game_petal_particle(flower, j);
            if (!dup_pg && q->pv == p->pv && pg_equal(q->pg, p->pg)) dup_pg = true;
            if (!dup_tint && q->pv == p->pv && tint_equal(q->tint, p->tint)) dup_tint = true;
            if (dup_pg && dup_tint) break;
        }
        if (!dup_pg) out->petal_unique_pv_pg++;
        if (!dup_tint) out->petal_unique_pv_tint++;
    }
    out->bouquet_petals = bouquet;
    out->skirt_petals = skirt;
    out->land_total = bouquet + skirt + flower->drift_petal_count + flower->land_confetti_count;
    if (out->land_slide_petals > 0) {
        out->land_petal_slide_min = slide_min;
        out->land_petal_slide_max = slide_max;
    }
    for (uint32_t i = 0; i < confetti; i++) {
        const app_particle_t *p = app_game_confetti_particle(flower, i);
        if (fabsf(p->z0 - APP_MOUTH_Z0) < 1e-3f) mouth++;
        if (i < flower->exit_confetti_count) {
            float gone = p->t0 + p->t_vis_exit;
            if (gone > out->exit_confetti_gone_time) out->exit_confetti_gone_time = gone;
        }
    }
    out->particles_at_mouth_z0 = mouth;
    if (petals > 0 && flower->exit_petal_count > 0) {
        out->mouth_z0 = flower->exit_petals[0].z0;
    }
    for (uint32_t i = 0; i < flower->sway_petal_count; i++) {
        const app_sway_petal_t *p = &flower->sway_petals[i];
        bool dup_pg = false, dup_tint = false;
        for (uint32_t j = 0; j < i; j++) {
            const app_sway_petal_t *q = &flower->sway_petals[j];
            if (!dup_pg && q->pv == p->pv && pg_equal(q->pg, p->pg)) dup_pg = true;
            if (!dup_tint && q->pv == p->pv && tint_equal(q->tint, p->tint)) dup_tint = true;
        }
        if (!dup_pg) out->sway_unique_pv_pg++;
        if (!dup_tint) out->sway_unique_pv_tint++;
    }
    for (uint32_t i = 0; i < petals; i++) {
        const app_particle_t *p = app_game_petal_particle(flower, i);
        app_particle_motion_t m;
        if (!app_game_particle_motion(p, tl, handle->has_shake2, handle->t_shake2, t, &m))
            continue;
        if (m.mode == APP_PARTICLE_MODE_FLY) {
            if (m.alpha > 0.004f) out->airborne_petals++;
        } else {
            if (m.alpha > 0.004f) out->resting_petals++;
            float sd = p->slide_d;
            if (sd > 0.0f) {
                float sf = 1.0f - expf(-m.tau / p->slide_tau);
                float disp = sd * sf;
                if (disp > out->max_rest_slide_px) out->max_rest_slide_px = disp;
                if (disp > 1.0f) out->resting_slid_petals++;
            }
        }
        if (m.alpha <= 0.004f) continue;
        out->petals_visible++;
        if (m.back) out->back_visible++;
        switch (p->category) {
            case APP_PARTICLE_CAT_EXIT_PETAL: out->exit_petals_visible++; break;
            case APP_PARTICLE_CAT_BOUQUET_PETAL:
                out->bouquet_visible++;
                out->land_petals_visible++;
                break;
            case APP_PARTICLE_CAT_SKIRT_PETAL:
                out->skirt_visible++;
                out->land_petals_visible++;
                break;
            case APP_PARTICLE_CAT_DRIFT_PETAL: out->drift_visible++; break;
            default: break;
        }
    }
    for (uint32_t i = 0; i < confetti; i++) {
        const app_particle_t *p = app_game_confetti_particle(flower, i);
        app_particle_motion_t m;
        if (!app_game_particle_motion(p, tl, handle->has_shake2, handle->t_shake2, t, &m))
            continue;
        if (m.alpha > 0.012f) {
            if (m.mode == APP_PARTICLE_MODE_FLY) out->airborne_confetti++;
            else out->resting_confetti++;
            out->confetti_visible++;
            if (p->category == APP_PARTICLE_CAT_EXIT_CONFETTI) out->exit_confetti_visible++;
            else out->land_confetti_visible++;
        }
        if (p->category == APP_PARTICLE_CAT_LAND_CONFETTI) {
            float raw = p->t0 + p->t_land;
            if (raw > out->raw_latest_landing) out->raw_latest_landing = raw;
        }
    }
    for (uint32_t i = 0; i < petals; i++) {
        const app_particle_t *p = app_game_petal_particle(flower, i);
        if (p->category == APP_PARTICLE_CAT_BOUQUET_PETAL ||
            p->category == APP_PARTICLE_CAT_SKIRT_PETAL ||
            p->category == APP_PARTICLE_CAT_DRIFT_PETAL) {
            float raw = p->t0 + p->t_land;
            if (raw > out->raw_latest_landing) out->raw_latest_landing = raw;
        }
    }
    /* Landing uses the baked t_land directly (no deadline clamp); "effective"
     * is kept as an alias of the true latest landing time for diagnostics. */
    out->effective_latest_landing = out->raw_latest_landing;
    out->airborne_total = out->airborne_petals + out->airborne_confetti;
    out->resting_total = out->resting_petals + out->resting_confetti;
}
