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
# Large runtime assets live in the flower_res data partition instead of the
# application image (see tools/build_data_partition.py); keep only the small
# Host/Engine generated asset set, if any.
raylib_lite_native_embed_assets("${CMAKE_CURRENT_LIST_DIR}/..")

# `mosaico.py game build --target iris` generates a wrapper project and copies
# the generic template partition table into it; the wrapper ignores this
# project's top-level CMake logic. Keep the wrapper's CSV in sync with the
# retained Flower layout (smaller main_app + flower_res data partition) before
# the partition_table and System Update targets read it at build time.
get_filename_component(_flower_project_root "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
if(NOT CMAKE_SOURCE_DIR STREQUAL _flower_project_root
   AND EXISTS "${_flower_project_root}/partitions.csv"
   AND EXISTS "${CMAKE_SOURCE_DIR}/partitions.csv")
    configure_file("${_flower_project_root}/partitions.csv"
                   "${CMAKE_SOURCE_DIR}/partitions.csv" COPYONLY)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${_flower_project_root}/partitions.csv")
endif()
