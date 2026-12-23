// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdbool.h>
#include "render_internal.h"

/* Try the optional prerecorded source for the show..reveal segment. Returns
 * true when the full frame was supplied (render_draw_frame returns early). */
bool flower_prerender_try_draw(render_ctx_t *ctx, const app_game_snapshot_t *snap);
