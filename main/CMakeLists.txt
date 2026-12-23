idf_component_register(
    SRCS "game_entry.c"
    PRIV_REQUIRES app_game_runtime examples_common ${RAYLIB_LITE_BOARD})
if(TARGET idf::espressif2022__raylib-lite-engine)
    idf_component_get_property(RAYLIB_LITE_ENGINE_ROOT espressif2022__raylib-lite-engine COMPONENT_DIR)
else()
    idf_component_get_property(RAYLIB_LITE_ENGINE_ROOT raylib-lite-engine COMPONENT_DIR)
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE RAYLIB_LITE_GAME_NATIVE=1)
include("${RAYLIB_LITE_ENGINE_ROOT}/tools/cmake/raylib_lite_native_assets.cmake")
raylib_lite_native_embed_assets("${CMAKE_CURRENT_LIST_DIR}/.."
    EXTRA_FILES petals.dat.z hero.dat.z fx.dat.z prerender_v11.bin prerender_scatter_v11.bin)
