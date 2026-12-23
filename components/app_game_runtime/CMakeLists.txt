idf_component_register(
    SRCS
        "app_game_runtime.c"
        "render_assets.c"
        "render_burst.c"
        "render_scene.c"
        "render_fast.c"
        "render_prerender.c"
        "flower_bench.c"
        "flower_probe.c"
        "flower_device_assets.c"
        "flower_device_prerender.c"
        "generated/fx_rose33_data.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private"
    REQUIRES examples_common
    PRIV_REQUIRES app_game raylib-lite-engine esp_iris esp_timer esp_driver_jpeg
                  esp_driver_ppa esp_rom esp_mm freertos heap)
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    RAYLIB_LITE_GAME_NATIVE=1
    FLOWER_BENCH_DEVICE=1)
# The Engine launcher logs a periodic stats block (native_game + raylib stats
# lines) every RAYLIB_LITE_NATIVE_STATS_SECONDS. Override it for this project
# without touching Engine sources: one year at 30 Hz (946,080,000 ticks, fits
# uint32) keeps the active flow free of ~100 ms log stalls.
set(FLOWER_ENGINE_STATS_SECONDS 31536000)
if(TARGET __idf_examples_common)
    target_compile_definitions(__idf_examples_common PRIVATE
        RAYLIB_LITE_NATIVE_STATS_SECONDS=${FLOWER_ENGINE_STATS_SECONDS})
else()
    cmake_language(DEFER CALL target_compile_definitions __idf_examples_common
        PRIVATE RAYLIB_LITE_NATIVE_STATS_SECONDS=${FLOWER_ENGINE_STATS_SECONDS})
endif()
