// SPDX-License-Identifier: Apache-2.0
/* Flower registry: first release contains the single 33-rose crushed-ice-blue
 * bouquet. Definitions are data-driven tables; there is no switching UI. */
#include <stddef.h>
#include "private/model_internal.h"

static const app_flower_data_t *const s_flowers[] = {
    &app_flower_crushed_ice_blue_rose_33,
};

#define APP_FLOWER_COUNT ((uint32_t)(sizeof(s_flowers) / sizeof(s_flowers[0])))

uint32_t app_game_flower_count(void) {
    return APP_FLOWER_COUNT;
}

const app_flower_data_t *app_game_flower_data_at(uint32_t index) {
    return index < APP_FLOWER_COUNT ? s_flowers[index] : NULL;
}

const app_flower_data_t *app_game_flower_data_default(void) {
    return s_flowers[0];
}

const app_flower_info_t *app_game_flower_at(uint32_t index) {
    const app_flower_data_t *data = app_game_flower_data_at(index);
    return data ? &data->info : NULL;
}

const app_flower_info_t *app_game_flower_default(void) {
    return &s_flowers[0]->info;
}
