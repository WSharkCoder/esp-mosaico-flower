// SPDX-License-Identifier: Apache-2.0
/* Test-only device bench RPC (service 0x2001 / method 1). Not part of the
 * Host simulator (game.sim.json). */
#pragma once
#include <stdbool.h>
#include "app_game.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Optional device microbenchmark hook invoked by the `probe` RPC. */
typedef bool (*flower_bench_probe_fn)(app_game_handle_t game, void *user_ctx);
void flower_bench_set_probe_handler(flower_bench_probe_fn fn, void *user_ctx);

/* Register the RPC handler. Call once from module initialize() on device. */
void flower_bench_init(void);
/* Unregister the RPC handler on shutdown. */
void flower_bench_shutdown(void);
/* Process queued RPC commands and, while a script is active, drive the
 * scripted 30 Hz update for this game-loop tick. Runs on the game-loop thread
 * only. Returns true when it already performed (or intentionally skipped) this
 * tick's app_game_update; false lets update() call app_game_update normally. */
bool flower_bench_step(app_game_handle_t game);

#ifdef __cplusplus
}
#endif
