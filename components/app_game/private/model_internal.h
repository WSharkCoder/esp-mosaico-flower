// SPDX-License-Identifier: Apache-2.0
#pragma once
/* Private model internals shared by app_game.c, particle_model.c and
 * flower_registry.c. Not part of the public API. */
#include <stdbool.h>
#include <stdint.h>
#include "particle_table.h"

#define APP_GAME_TICK_DT (1.0 / 30.0)
#define APP_MAX_SWAY_EVENTS 8u
#define APP_FIRE_BURST_FRAMES (1.0f / 15.0f)
#define APP_MOUTH_Z0 98.9949492f

typedef struct {
    uint8_t mode; /* APP_PARTICLE_MODE_* */
    bool flip;
    bool back;
    float x, y, rot, sq, alpha, shade, bright, s, z, X, Y, sha, tau;
} app_particle_motion_t;

typedef struct {
    uint8_t axis; /* app_sway_axis_t */
    float t;
} app_sway_event_t;

/** Evaluate one baked particle at design time t. Returns false when culled. */
bool app_game_particle_motion(const app_particle_t *p, const app_flower_timeline_t *tl,
                              bool has_shake2, float t_shake2, float t,
                              app_particle_motion_t *out);

/** Pool indexing: petals = exit, land, drift; confetti = exit, land. */
uint32_t app_game_petal_total(const app_flower_data_t *flower);
uint32_t app_game_confetti_total(const app_flower_data_t *flower);
const app_particle_t *app_game_petal_particle(const app_flower_data_t *flower, uint32_t index);
const app_particle_t *app_game_confetti_particle(const app_flower_data_t *flower, uint32_t index);

/** Evaluate and fill the public draw record; returns false when culled. */
bool app_game_eval_petal_core(const app_flower_data_t *flower,
                              const app_flower_timeline_t *tl, bool has_shake2,
                              float t_shake2, uint32_t index, float t,
                              app_particle_draw_t *out);
bool app_game_eval_confetti_core(const app_flower_data_t *flower,
                                 const app_flower_timeline_t *tl, bool has_shake2,
                                 float t_shake2, uint32_t index, float t,
                                 app_particle_draw_t *out);

/** Registry internals. */
extern const app_flower_data_t app_flower_crushed_ice_blue_rose_33;
const app_flower_data_t *app_game_flower_data_at(uint32_t index);
const app_flower_data_t *app_game_flower_data_default(void);

/** Inline math shared with the model. */
static inline float app_clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float app_clamp01(float v) {
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

static inline float app_smooth(float x) {
    x = app_clamp01(x);
    return x * x * (3.0f - 2.0f * x);
}

static inline float app_lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

static inline float app_ease_out(float x, float power) {
    x = app_clamp01(x);
    float inv = 1.0f - x;
    if (power == 2.0f) {
        return 1.0f - inv * inv;
    }
    if (power == 1.5f) {
        return 1.0f - inv * __builtin_sqrtf(inv);
    }
    return 1.0f - __builtin_powf(inv, power);
}
