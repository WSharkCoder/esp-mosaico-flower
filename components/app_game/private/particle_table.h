// SPDX-License-Identifier: Apache-2.0
#pragma once
/* Private baked-table layout shared by generated particle tables and the
 * model. Do not include from the renderer; use app_game.h instead. */
#include <stdbool.h>
#include <stdint.h>
#include "../include/app_game.h"

typedef struct {
    float w, h;
    float t0, t_land, t_vis_exit;
    float tx, ty, rx, ry;
    float rot_rest, rot0, spin, rot_wob, flip_ph, flip_rate, sq_min, sq_rest;
    float fl_amp, fl_per, fl_ph, alpha, shadow_w, twinkle;
    float cush_r, cush_k, hop, rock_a, rock_p, rock_tau;
    float sdx, sdy, slide_d, slide_tau, slide_rot;
    float x0, y0, z0, ux, uy, vh, vz0, g, ku, kf, kx, ta, R;
    float bux, buy, bh, bvz, bg, bku, bkf, bkx, bspin, bflip, bsq_min;
    float bfl_a, bfl_per, bfl_ph, bdelay;
    uint8_t kind, ckind, pv, flags, category;
    uint8_t pg[5];
    uint8_t tint[3];
    uint8_t col[3];
} app_particle_t;

typedef struct app_flower_data {
    const app_particle_t *exit_petals;
    uint32_t exit_petal_count;
    const app_particle_t *land_petals;
    uint32_t land_petal_count;
    const app_particle_t *drift_petals;
    uint32_t drift_petal_count;
    const app_particle_t *exit_confetti;
    uint32_t exit_confetti_count;
    const app_particle_t *land_confetti;
    uint32_t land_confetti_count;
    const app_sway_petal_t *sway_petals;
    uint32_t sway_petal_count;
    app_flower_info_t info;
} app_flower_data_t;
