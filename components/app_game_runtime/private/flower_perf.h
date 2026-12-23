// SPDX-License-Identifier: Apache-2.0
/* Device-only flower_perf hooks shared by the runtime and bench RPC. */
#pragma once
#include <stdbool.h>

/* Initialize static profiling state. Production starts unarmed (silent, no
 * timer reads in the frame path); bench RPC commands arm it explicitly. */
void flower_perf_init(void);

/* Arm/disarm profiling. Armed frames are accumulated in RAM only; nothing is
 * logged until flower_perf_emit_now() drains the buffered summaries. */
void flower_perf_set_armed(bool armed);
bool flower_perf_armed(void);

/* Clear buffered summaries and current buckets. Called on the game-loop thread
 * when the bench starts a fresh script/soak or receives `reset`. */
void flower_perf_reset(void);

/* Emit every buffered summary line once (closed phases, periodic `rest`
 * windows and `all`), then clear the buffers. Called on the game-loop thread
 * from the bench `perf` command. */
void flower_perf_emit_now(void);
