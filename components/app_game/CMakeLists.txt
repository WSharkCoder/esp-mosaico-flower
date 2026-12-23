idf_component_register(
    SRCS
        "app_game.c"
        "particle_model.c"
        "flower_registry.c"
        "generated/flower_rose33_def.c"
        "generated/flower_rose33_exit_petals.c"
        "generated/flower_rose33_land_petals.c"
        "generated/flower_rose33_drift_petals.c"
        "generated/flower_rose33_exit_confetti.c"
        "generated/flower_rose33_land_confetti.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private")
