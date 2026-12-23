// SPDX-License-Identifier: Apache-2.0
/* Private constants shared by the generated FX tables and the renderer.
 * Not exported from app_game_runtime. */
#pragma once
#include "../generated/fx_rose33_data.h"

/* Perspective and 45-degree mouth geometry baked into render.py v11:
 * POP_ZM = POP_L3 * cos(45 deg) is the mouth world height z0. */
#define APP_FX_POP_ZM 98.9949492f
#define APP_FX_HCAM 520.0f
#define APP_FX_PCX 240.0f
#define APP_FX_PCY 240.0f
