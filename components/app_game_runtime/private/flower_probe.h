// SPDX-License-Identifier: Apache-2.0
/* Device-only bench microbenchmark entry (flower_bench RPC `probe`). */
#pragma once
#include <stdbool.h>
#include "app_game.h"

#ifdef __cplusplus
extern "C" {
#endif

struct render_ctx;

/* Run all probe items once and emit `flower_probe ...` log lines. The caller
 * resets the game to OFF after this returns. */
bool flower_probe_run(app_game_handle_t game, struct render_ctx *render_ctx);

#ifdef __cplusplus
}
#endif
