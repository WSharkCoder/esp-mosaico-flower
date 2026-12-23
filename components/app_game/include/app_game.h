// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Opaque model owned by one loop; no concurrent or ISR access.
 * Lifecycle and timing contracts: ../README.md. */
typedef struct app_game *app_game_handle_t;

typedef enum {
    APP_GAME_OK = 0,
    APP_GAME_INVALID_ARGUMENT,
    APP_GAME_NO_MEMORY,
} app_game_err_t;

typedef struct {
    uint16_t width;    /**< Viewport width in pixels, 1..65535. */
    uint16_t height;   /**< Viewport height in pixels, 1..65535. */
} app_game_config_t;

/** Interaction phases, driven by gestures and the flower timeline.
 * OFF is pure black and waits for shake #1. SHOW -> CHARGE -> FIRE -> BURST
 * runs on the fixed design clock from the wake time (0.6 s). REVEAL begins at
 * the flower definition's reveal time; REST starts at the table-derived latest
 * landing time (land_deadline, 3.28342 s).
 * Shake #2 starts SCATTER; tilts drive the SWAY_* phases afterwards; a tap
 * starts TAP_TEXT -> TEXT_FADE -> DARK and then returns to OFF. */
typedef enum {
    APP_PHASE_OFF = 0,
    APP_PHASE_SHOW,
    APP_PHASE_CHARGE,
    APP_PHASE_FIRE,
    APP_PHASE_BURST,
    APP_PHASE_REVEAL,
    APP_PHASE_REST,
    APP_PHASE_SCATTER,
    APP_PHASE_SWAY_READY,
    APP_PHASE_SWAY_UP_DOWN,
    APP_PHASE_SWAY_LEFT_RIGHT,
    APP_PHASE_SWAY_SETTLE,
    APP_PHASE_TAP_TEXT,
    APP_PHASE_TEXT_FADE,
    APP_PHASE_DARK,
} app_phase_t;

typedef enum {
    APP_SWAY_UP_DOWN = 0,
    APP_SWAY_LEFT_RIGHT = 1,
} app_sway_axis_t;

typedef enum {
    APP_PARTICLE_MODE_FLY = 0,
    APP_PARTICLE_MODE_REST = 1,
} app_particle_mode_t;

/* Particle flags / categories mirrored by generated tables. */
#define APP_PARTICLE_FLAG_LAND    0x01u
#define APP_PARTICLE_FLAG_DRIFTER 0x02u
#define APP_PARTICLE_FLAG_FRONT   0x04u
#define APP_PARTICLE_FLAG_CROSS   0x08u
#define APP_PARTICLE_FLAG_FLIP    0x10u

enum {
    APP_PARTICLE_CAT_EXIT_PETAL = 0,
    APP_PARTICLE_CAT_BOUQUET_PETAL = 1,
    APP_PARTICLE_CAT_SKIRT_PETAL = 2,
    APP_PARTICLE_CAT_DRIFT_PETAL = 3,
    APP_PARTICLE_CAT_EXIT_CONFETTI = 4,
    APP_PARTICLE_CAT_LAND_CONFETTI = 5,
};

/** Data-driven flower palette (RGB 0..255). */
typedef struct {
    uint8_t bg[3];
    uint8_t bgd[3];
    uint8_t sway_bg[3];
    uint8_t ice[3];
    uint8_t ice_light[3];
    uint8_t pale[3];
    uint8_t white[3];
    uint8_t scrim[3];
    uint8_t text[3];
    uint8_t shadow[3];
} app_flower_palette_t;

/** Timeline constants in design seconds. wake/fire/reveal are absolute on the
 * design clock (0.6 / 1.1333 / 1.8933); the *_off and scatter_done values are
 * offsets from the corresponding gesture time. rest_done and land_deadline are
 * derived from the baked particle tables as max(t0 + t_land) = 3.28342 s. */
typedef struct {
    float wake;
    float fire;
    float reveal;
    float reveal_dur;
    float charge_dur;
    float fire_burst;
    float rest_done;
    float land_deadline;
    float scatter_done;
    float text_fade_off;
    float dark_in_off;
    float dark_dur;
    float sheen_freeze_off;
    float sway_dur;
    float sway_zoom;
    float sway_hold;
    float sway_settle;
    float loop_off;
} app_flower_timeline_t;

typedef struct {
    const char *id;
    const char *name;
    const char *language_line;
    uint16_t rose_count;
    uint16_t petal_count;
    uint16_t confetti_count;
    uint16_t land_total;
    uint16_t petal_variant_count;
    uint16_t sway_petal_count;
    app_flower_palette_t palette;
    app_flower_timeline_t timeline;
} app_flower_info_t;

/** Public snapshot of the shared model. */
typedef struct {
    uint32_t tick;       /**< Update count, wraps modulo 2^32; not milliseconds. */
    int32_t pointer_x;   /**< Pixels from left edge, 0..width-1. */
    int32_t pointer_y;   /**< Pixels from top edge, 0..height-1. */
    bool pointer_down;
    bool paused;
    bool active;         /**< Design clock running (phase != OFF). */
    app_phase_t phase;
    float design_t;      /**< Design seconds; 0 while OFF. */
    float hero_a;        /**< Bouquet reveal opacity, exactly 0 before reveal. */
    bool has_shake2;
    float t_shake2;      /**< Design seconds of shake #2, -1 when unset. */
    bool scatter_done;
    bool has_swayed;
    float t_sway_ud;     /**< Latest accepted up/down sway gesture time, -1 unset. */
    float t_sway_lr;     /**< Latest accepted left/right sway gesture time, -1 unset. */
    float first_sway_t;  /**< First accepted sway gesture time, -1 unset. */
    float sway_seq_end;  /**< Settle start of the current sway sequence, -1 unset. */
    bool has_tap;
    float t_tap;         /**< Design seconds of accepted tap, -1 unset. */
    int32_t tap_x;
    int32_t tap_y;
    float text_alpha;    /**< Current language-line opacity (0 when untapped). */
} app_game_snapshot_t;

/** Evaluated particle state handed to the renderer (pure data, no graphics). */
typedef struct {
    uint8_t kind;       /**< 0 petal, 1 confetti. */
    uint8_t ckind;      /**< Confetti: 1 dot, 0 rectangle/strip. */
    uint8_t flags;      /**< APP_PARTICLE_FLAG_* from the baked table. */
    uint8_t category;   /**< APP_PARTICLE_CAT_*. */
    uint8_t mode;       /**< APP_PARTICLE_MODE_*. */
    uint8_t pv;         /**< Petal variant 0..27. */
    uint8_t tint[3];    /**< Per-particle RGB tint (unique grade approximation). */
    uint8_t col[3];     /**< Confetti base colour. */
    bool flip;          /**< Mirror sprite horizontally. */
    bool back;          /**< Draw the paler back face (flight tumble only). */
    float x, y;         /**< Projected screen position. */
    float rot;          /**< Degrees, design/PIL convention (CCW positive). */
    float sq;           /**< Vertical squash factor. */
    float alpha;        /**< 0..1 opacity. */
    float shade;        /**< Confetti shading 0..1. */
    float bright;       /**< Confetti brightening 0..1. */
    float s;            /**< Perspective scale. */
    float z, X, Y;      /**< Elevation and world-space position. */
    float sha;          /**< Contact-shadow strength envelope. */
    float tau;          /**< Flight age or time since landing. */
    float w, h;         /**< Current sprite width/height (baked w/h * s). */
    float shadow_w;     /**< Contact-shadow width before perspective growth. */
    float shadow_rot;   /**< Contact-shadow rotation in degrees. */
} app_particle_draw_t;

/** Immutable particle metadata for tests and diagnostics. */
typedef struct {
    uint8_t kind, ckind, pv, flags, category;
    uint8_t pg[5];
    uint8_t tint[3];
    uint8_t col[3];
    float w, h, t0, t_land, t_vis_exit, slide_d, shadow_w;
} app_game_particle_info_t;

typedef struct {
    float x, y, w, rot, ph;
    uint8_t flip, pv;
    uint8_t pg[5];
    uint8_t tint[3];
} app_sway_petal_t;

/** Pose and presentation state of the gesture-driven sway at design time t. */
typedef struct {
    bool has_sway;      /**< A sway gesture was accepted at or before t. */
    bool sway_branch;   /**< Use the sway presentation branch at t. */
    bool echo_active;   /**< Draw trailing echo passes at t. */
    float echo_min_t;   /**< Earliest valid echo time (current sequence start). */
    float pose_cx, pose_cy, pose_size, pose_rot;
} app_sway_eval_t;

typedef struct {
    uint8_t axis;          /**< APP_SWAY_UP_DOWN / APP_SWAY_LEFT_RIGHT. */
    float t0;              /**< Gesture time (sinusoid origin). */
    float t1;              /**< Segment end (next gesture time or t0 + sway_dur). */
    float seq_start;       /**< First gesture time of the sequence. */
    float seq_end;         /**< Settle start (last gesture + sway_dur). */
    float seq_settle_end;  /**< End of the 0.16 s settle. */
} app_sway_segment_t;

/** Aggregate counters for verification (static + evaluated at a design time). */
typedef struct {
    uint32_t exit_petals, land_petals, bouquet_petals, skirt_petals, drift_petals;
    uint32_t exit_confetti, land_confetti, petals_total, confetti_total, land_total, sway_petals;
    uint32_t petal_unique_pv_pg, sway_unique_pv_pg;
    uint32_t petal_unique_pv_tint, sway_unique_pv_tint;
    uint32_t late_stream_petals;
    float late_stream_min_delay, late_stream_max_delay;
    uint32_t land_slide_petals;
    float land_petal_slide_min, land_petal_slide_max;
    uint32_t particles_at_mouth_z0;
    float mouth_z0;
    float exit_petals_gone_time, exit_confetti_gone_time;
    float raw_latest_landing;       /**< Max baked t0 + t_land (3.28342 s). */
    float effective_latest_landing; /**< Actual landing time used; equals raw. */
    uint32_t petals_visible, confetti_visible;
    uint32_t exit_petals_visible, exit_confetti_visible;
    uint32_t land_petals_visible, drift_visible, bouquet_visible, skirt_visible, land_confetti_visible;
    uint32_t airborne_petals, airborne_confetti, airborne_total;
    uint32_t resting_petals, resting_confetti, resting_total;
    uint32_t back_visible;
    uint32_t resting_slid_petals;
    float max_rest_slide_px;
} app_game_stats_t;

/** Copy config and create a caller-owned model; arguments must be non-NULL.
 * Width/height must be positive; clears *out_handle on failure.
 * Returns APP_GAME_OK, APP_GAME_INVALID_ARGUMENT or APP_GAME_NO_MEMORY. */
app_game_err_t app_game_create(const app_game_config_t *config, app_game_handle_t *out_handle);

/** Free the model and clear the handle; borrowed copies become invalid.
 * NULL pointer/handle is a no-op. */
void app_game_destroy(app_game_handle_t *handle);

/** Reset input, tick, pause and animation state to OFF; keep viewport.
 * NULL is a no-op. */
void app_game_reset(app_game_handle_t handle);
/** Change pause state. NULL is a no-op. Pausing stops ticks, not input recording. */
void app_game_set_paused(app_game_handle_t handle, bool paused);
/** Set pointer coordinates in pixels (clamped to viewport) and button state.
 * A false->true transition is a tap gesture at those coordinates.
 * NULL handle is a no-op. */
void app_game_set_pointer(app_game_handle_t handle, int32_t x, int32_t y, bool pressed);

/** Gesture entry points shared by Host input mappings and device drivers.
 * gesture_shake wakes from OFF, or triggers the single scatter after the rest
 * deadline. gesture_sway is accepted only after the scatter has finished and
 * switches or restarts the sway sequence. gesture_tap is accepted once in the
 * post-scatter phase. All return true when the model accepted the gesture. */
bool app_game_gesture_shake(app_game_handle_t handle);
bool app_game_gesture_sway(app_game_handle_t handle, app_sway_axis_t axis);
bool app_game_gesture_tap(app_game_handle_t handle, int32_t x, int32_t y);

/** Feed one accelerometer sample in g units (BMI270 path; ~50 Hz). Applies a
 * gravity-tracking baseline and emits shake / sway gestures into the same
 * model entry points. Returns true when a gesture was accepted. */
bool app_game_imu_sample(app_game_handle_t handle, float ax, float ay, float az);

/** Advance one fixed tick unless paused; the caller supplies cadence (30 Hz).
 * NULL handle is a no-op; no rendering or hardware access. */
void app_game_update(app_game_handle_t handle);

/** Return a value snapshot on the owning loop; NULL returns all zeros. */
app_game_snapshot_t app_game_read(app_game_handle_t handle);

/** Human-readable phase name ("off", "show", ...). */
const char *app_game_phase_name(app_phase_t phase);

/** Flower registry: data-driven definitions, no runtime switching UI. */
uint32_t app_game_flower_count(void);
const app_flower_info_t *app_game_flower_at(uint32_t index);
const app_flower_info_t *app_game_flower_default(void);
/** Flower assigned to a model instance (NULL returns the default). */
const app_flower_info_t *app_game_flower_info(app_game_handle_t handle);

/** Evaluated particle tables (no graphics). Index ranges follow the baked
 * pools: petals = exit 700 + land 157 + drift 200; confetti = exit 410 + land 190. */
uint32_t app_game_petal_count(app_game_handle_t handle);
uint32_t app_game_confetti_count(app_game_handle_t handle);
bool app_game_eval_petal_at(app_game_handle_t handle, uint32_t index, float t,
                            app_particle_draw_t *out);
bool app_game_eval_confetti_at(app_game_handle_t handle, uint32_t index, float t,
                               app_particle_draw_t *out);
bool app_game_particle_info_at(app_game_handle_t handle, bool confetti, uint32_t index,
                               app_game_particle_info_t *out);
/** Static twinkle parameters for a settled confetti particle (renderer fast path). */
bool app_game_confetti_rest_params(app_game_handle_t handle, uint32_t index,
                                   float *alpha, float *twinkle, float *flip_ph,
                                   float *t0, float *t_land);

/** Sway pose/history evaluated at design time t (safe for echo look-back). */
void app_game_eval_sway_at(app_game_handle_t handle, float t, app_sway_eval_t *out);
/** Current sequence segments (up to max_count); returns the number written. */
uint32_t app_game_sway_segments(app_game_handle_t handle, app_sway_segment_t *out,
                                uint32_t max_count);
uint32_t app_game_sway_petal_count(app_game_handle_t handle);
bool app_game_sway_petal_at(app_game_handle_t handle, uint32_t index, app_sway_petal_t *out);

/** Fill static counters and evaluated visibility at design time t. */
void app_game_stats_at(app_game_handle_t handle, float t, app_game_stats_t *out);

#ifdef __cplusplus
}
#endif
