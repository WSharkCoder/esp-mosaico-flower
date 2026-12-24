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
        "flower_device_data.c"
        "flower_device_assets.c"
        "flower_device_prerender.c"
        "generated/fx_rose33_data.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private"
    REQUIRES examples_common
    PRIV_REQUIRES app_game raylib-lite-engine esp_iris esp_timer esp_driver_jpeg
                  esp_driver_ppa esp_rom esp_mm esp_partition freertos heap)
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

# Build the external flower_res data-partition image (cropped FLZ1 atlases and
# the two FLPR prerender segments) and publish it to the System Update bundle.
set(FLOWER_PROJECT_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
set(FLOWER_ASSETS_SRC "${FLOWER_PROJECT_ROOT}/assets_src")
set(FLOWER_DATA_SCRIPT "${FLOWER_PROJECT_ROOT}/tools/build_data_partition.py")
set(FLOWER_DATA_PARTITION_CSV "${FLOWER_PROJECT_ROOT}/partitions.csv")
set(FLOWER_DATA_IMAGE "${CMAKE_CURRENT_BINARY_DIR}/flower_data.bin")
add_custom_command(
    OUTPUT "${FLOWER_DATA_IMAGE}"
    COMMAND "${PYTHON}" "${FLOWER_DATA_SCRIPT}"
        --assets-src "${FLOWER_ASSETS_SRC}"
        --output "${FLOWER_DATA_IMAGE}"
        --partition-csv "${FLOWER_DATA_PARTITION_CSV}"
    DEPENDS
        "${FLOWER_DATA_SCRIPT}"
        "${FLOWER_ASSETS_SRC}/prepare_assets.py"
        "${FLOWER_ASSETS_SRC}/petals.dat"
        "${FLOWER_ASSETS_SRC}/hero.dat"
        "${FLOWER_ASSETS_SRC}/fx.dat"
        "${FLOWER_ASSETS_SRC}/prerender_v11.bin"
        "${FLOWER_ASSETS_SRC}/prerender_scatter_v11.bin"
        "${FLOWER_DATA_PARTITION_CSV}"
    COMMENT "Building flower_res data partition image"
    VERBATIM)
add_custom_target(flower_data_partition DEPENDS "${FLOWER_DATA_IMAGE}")
set_property(GLOBAL APPEND PROPERTY MOSAICO_SYSTEM_UPDATE_DATA_LABELS flower_res)
set_property(GLOBAL PROPERTY MOSAICO_SYSTEM_UPDATE_DATA_flower_res_IMAGE
    "${FLOWER_DATA_IMAGE}")
set_property(GLOBAL PROPERTY MOSAICO_SYSTEM_UPDATE_DATA_flower_res_TARGET
    flower_data_partition)
