// SPDX-License-Identifier: Apache-2.0
/* Test-only device bench RPC (service 0x2001 / method 1). The Iris RPC handler
 * runs on the Iris task and only pushes small commands into a fixed SPSC ring;
 * every app_game_* call and log executes on the game-loop task in
 * flower_bench_step(). Not compiled into the Host simulator. */
#include "flower_bench.h"

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_iris.h"
#include "esp_log.h"
#include "private/flower_perf.h"

#if defined(ESP_PLATFORM)
#include "private/flower_device_data.h"
#include "private/flower_device_prerender.h"
/* Defined in render_fast.c (device-only runtime sway helper tuning). */
void render_fast_sway_helper_config(int prio, int split, int gcap);
#endif

#define BENCH_RPC_SERVICE_ID 0x2001u
#define BENCH_RPC_METHOD_ID 1u
#define BENCH_QUEUE_CAP 16u
#define BENCH_CMD_MAX_BYTES 48u
#define BENCH_SCRIPT_LAST_K 320u

/* Same action codes as the Host interaction script (dispatch_action). */
enum {
    BENCH_ACTION_SHAKE = 10,
    BENCH_ACTION_SWAY_UD = 11,
    BENCH_ACTION_SWAY_LR = 12,
    BENCH_ACTION_TAP = 13,
    BENCH_TAP_X = 240,
    BENCH_TAP_Y = 392,
};

enum {
    BENCH_CMD_GESTURE = 1,
    BENCH_CMD_SCRIPT,
    BENCH_CMD_HOLD,
    BENCH_CMD_RESET,
    BENCH_CMD_PAUSE,
    BENCH_CMD_RESUME,
    BENCH_CMD_PERF,
    BENCH_CMD_SOAK,
    BENCH_CMD_PROBE,
    BENCH_CMD_IMU,
#if defined(ESP_PLATFORM)
    BENCH_CMD_SWAYCFG,
    BENCH_CMD_PRINPUT,
    BENCH_CMD_MAPCTL,
#endif
};

#define BENCH_IMU_LIMIT_MG 2147483647LL

enum {
    BENCH_SOAK_REST = 0,
    BENCH_SOAK_READY = 1,
    BENCH_SOAK_POST = 2,
};

typedef struct {
    uint8_t type;
    uint8_t mode;
    int32_t arg;
    int32_t arg2;
    int32_t arg3;
} bench_cmd_t;

static const char *TAG = "flower";
static bench_cmd_t s_queue[BENCH_QUEUE_CAP];
static atomic_uint s_head;
static atomic_uint s_tail;
static bool s_rpc_registered;
static bool s_script_active;
static uint32_t s_script_k;
static bool s_hold_pending;
static uint32_t s_hold_target_ms;
static bool s_soak_active;
static bool s_soak_reset_pending;
static uint8_t s_soak_mode;
static uint32_t s_soak_ticks_left;
static uint32_t s_soak_duration_ms;
static uint32_t s_soak_k;
static flower_bench_probe_fn s_probe_fn;
static void *s_probe_ctx;

static bool bench_enqueue_ex2(uint8_t type, int32_t arg, int32_t arg2, int32_t arg3,
                              uint8_t mode)
{
    unsigned head = atomic_load_explicit(&s_head, memory_order_relaxed);
    unsigned tail = atomic_load_explicit(&s_tail, memory_order_acquire);
    if (head - tail >= BENCH_QUEUE_CAP) return false;
    s_queue[head % BENCH_QUEUE_CAP] = (bench_cmd_t){
        .type = type, .mode = mode, .arg = arg, .arg2 = arg2, .arg3 = arg3};
    atomic_store_explicit(&s_head, head + 1u, memory_order_release);
    return true;
}

static bool bench_enqueue_ex(uint8_t type, int32_t arg, uint8_t mode)
{
    return bench_enqueue_ex2(type, arg, 0, 0, mode);
}

static bool bench_enqueue(uint8_t type, int32_t arg)
{
    return bench_enqueue_ex(type, arg, 0u);
}

static bool bench_dequeue(bench_cmd_t *out)
{
    unsigned tail = atomic_load_explicit(&s_tail, memory_order_relaxed);
    unsigned head = atomic_load_explicit(&s_head, memory_order_acquire);
    if (tail == head) return false;
    *out = s_queue[tail % BENCH_QUEUE_CAP];
    atomic_store_explicit(&s_tail, tail + 1u, memory_order_release);
    return true;
}

static bool bench_span_eq(const uint8_t *p, size_t n, const char *s)
{
    const size_t len = strlen(s);
    return n == len && memcmp(p, s, len) == 0;
}

static bool bench_parse_u32(const uint8_t *p, size_t n, uint32_t *out)
{
    if (!p || !n || n > 10 || !out) return false;
    uint64_t value = 0;
    for (size_t i = 0; i < n; ++i) {
        if (p[i] < '0' || p[i] > '9') return false;
        value = value * 10u + (uint64_t)(p[i] - '0');
        if (value > 600000u) return false;
    }
    *out = (uint32_t)value;
    return true;
}

static bool bench_parse_i32_token(const uint8_t **pp, const uint8_t *end, int32_t *out)
{
    const uint8_t *p = *pp;
    while (p < end && (*p == ' ' || *p == '\t')) ++p;
    if (p == end) return false;
    bool neg = false;
    if (*p == '-' || *p == '+') {
        neg = *p == '-';
        ++p;
    }
    const uint8_t *digits = p;
    uint64_t value = 0;
    while (p < end && *p >= '0' && *p <= '9') {
        if (p - digits >= 10) return false;
        value = value * 10u + (uint64_t)(*p - '0');
        ++p;
    }
    if (p == digits) return false;
    if (p < end && *p != ' ' && *p != '\t') return false;
    if (value > (uint64_t)BENCH_IMU_LIMIT_MG) return false;
    *out = (int32_t)(neg ? -(int32_t)value : (int32_t)value);
    *pp = p;
    return true;
}

static bool bench_parse_imu(const uint8_t *p, size_t n, int32_t out[3])
{
    const uint8_t *end = p + n;
    for (int i = 0; i < 3; ++i) {
        if (!bench_parse_i32_token(&p, end, &out[i])) return false;
    }
    while (p < end && (*p == ' ' || *p == '\t')) ++p;
    return p == end;
}

static esp_err_t bench_rpc(const esp_iris_rpc_request_t *request,
                           uint8_t *response, size_t response_capacity,
                           size_t *response_size, void *user_ctx)
{
    (void)user_ctx;
    if (!request || !request->payload || !response || !response_size) {
        return ESP_ERR_INVALID_ARG;
    }
    if (response_capacity < 2) return ESP_ERR_INVALID_SIZE;
    if (request->payload_size == 0 || request->payload_size > BENCH_CMD_MAX_BYTES) {
        return ESP_ERR_INVALID_SIZE;
    }

    const uint8_t *p = request->payload;
    size_t n = request->payload_size;
    while (n && (p[0] == ' ' || p[0] == '\t')) {
        ++p;
        --n;
    }
    while (n && (p[n - 1] == ' ' || p[n - 1] == '\t' ||
                 p[n - 1] == '\r' || p[n - 1] == '\n')) {
        --n;
    }
    if (!n) return ESP_ERR_INVALID_ARG;
    size_t cmd_len = 0;
    while (cmd_len < n && p[cmd_len] != ' ' && p[cmd_len] != '\t') ++cmd_len;
    const uint8_t *cmd = p;
    const uint8_t *arg = p + cmd_len;
    size_t arg_len = n - cmd_len;
    while (arg_len && (arg[0] == ' ' || arg[0] == '\t')) {
        ++arg;
        --arg_len;
    }

    bool ok = false;
    if (bench_span_eq(cmd, cmd_len, "gesture")) {
        uint32_t code = 0;
        if (arg_len && bench_parse_u32(arg, arg_len, &code) &&
            code >= BENCH_ACTION_SHAKE && code <= BENCH_ACTION_TAP) {
            ok = bench_enqueue(BENCH_CMD_GESTURE, (int32_t)code);
        }
    } else if (arg_len == 0 && bench_span_eq(cmd, cmd_len, "script")) {
        ok = bench_enqueue(BENCH_CMD_SCRIPT, 0);
    } else if (bench_span_eq(cmd, cmd_len, "hold")) {
        uint32_t target_ms = 0;
        if (arg_len && bench_parse_u32(arg, arg_len, &target_ms)) {
            ok = bench_enqueue(BENCH_CMD_HOLD, (int32_t)target_ms);
        }
    } else if (arg_len == 0 && bench_span_eq(cmd, cmd_len, "reset")) {
        ok = bench_enqueue(BENCH_CMD_RESET, 0);
    } else if (arg_len == 0 && bench_span_eq(cmd, cmd_len, "pause")) {
        ok = bench_enqueue(BENCH_CMD_PAUSE, 0);
    } else if (arg_len == 0 && bench_span_eq(cmd, cmd_len, "resume")) {
        ok = bench_enqueue(BENCH_CMD_RESUME, 0);
    } else if (arg_len == 0 && bench_span_eq(cmd, cmd_len, "perf")) {
        ok = bench_enqueue(BENCH_CMD_PERF, 0);
    } else if (bench_span_eq(cmd, cmd_len, "soak")) {
        if (arg_len) {
            const uint8_t *q = arg;
            size_t qn = arg_len;
            uint32_t duration_ms = 0;
            bool have_digits = false;
            uint64_t value = 0;
            size_t di = 0;
            while (di < qn && q[di] >= '0' && q[di] <= '9' && di < 10) {
                value = value * 10u + (uint64_t)(q[di] - '0');
                ++di;
                have_digits = true;
            }
            bool digits_ok = have_digits && di <= 10 && value <= 600000u && value > 0u;
            const size_t ws_start = di;
            while (di < qn && (q[di] == ' ' || q[di] == '	')) ++di;
            uint8_t mode = BENCH_SOAK_REST;
            bool mode_ok = true;
            if (digits_ok && di < qn) {
                if (di == ws_start) mode_ok = false;
                const uint8_t *mtok = q + di;
                size_t mlen = qn - di;
                while (mlen && (mtok[mlen - 1] == ' ' || mtok[mlen - 1] == '	')) --mlen;
                if (bench_span_eq(mtok, mlen, "post")) mode = BENCH_SOAK_POST;
                else if (bench_span_eq(mtok, mlen, "ready")) mode = BENCH_SOAK_READY;
                else mode_ok = false;
            }
            if (digits_ok && mode_ok) {
                duration_ms = (uint32_t)value;
                ok = bench_enqueue_ex(BENCH_CMD_SOAK, (int32_t)duration_ms, mode);
            }
        }
    } else if (arg_len == 0 && bench_span_eq(cmd, cmd_len, "probe")) {
        ok = bench_enqueue(BENCH_CMD_PROBE, 0);
    } else if (bench_span_eq(cmd, cmd_len, "imu")) {
        int32_t xyz[3];
        if (arg_len && bench_parse_imu(arg, arg_len, xyz)) {
            ok = bench_enqueue_ex2(BENCH_CMD_IMU, xyz[0], xyz[1], xyz[2], 0u);
        }
#if defined(ESP_PLATFORM)
    } else if (bench_span_eq(cmd, cmd_len, "swaycfg")) {
        const uint8_t *q = arg;
        const uint8_t *end = arg + arg_len;
        int32_t prio = 0, split = 0, gcap = 768;
        if (arg_len && bench_parse_i32_token(&q, end, &prio) &&
            bench_parse_i32_token(&q, end, &split)) {
            while (q < end && (*q == ' ' || *q == '\t')) ++q;
            bool args_ok = true;
            if (q < end) {
                if (bench_parse_i32_token(&q, end, &gcap)) {
                    while (q < end && (*q == ' ' || *q == '\t')) ++q;
                } else {
                    args_ok = false;
                }
            }
            if (args_ok && q == end && prio >= 0 && prio <= 31 &&
                split >= 0 && split <= 480 &&
                gcap >= 128 && gcap <= 768) {
                ok = bench_enqueue_ex2(BENCH_CMD_SWAYCFG, prio, split, gcap, 0u);
            }
        }
    } else if (bench_span_eq(cmd, cmd_len, "prinput")) {
        int32_t mode = 0;
        const uint8_t *q = arg;
        const uint8_t *end = arg + arg_len;
        if (arg_len && bench_parse_i32_token(&q, end, &mode)) {
            while (q < end && (*q == ' ' || *q == '\t')) ++q;
            if (q == end && mode >= 0 && mode <= 2) {
                ok = bench_enqueue(BENCH_CMD_PRINPUT, mode);
            }
        }
    } else if (bench_span_eq(cmd, cmd_len, "mapctl")) {
        int32_t action = -1;
        const uint8_t *q = arg;
        const uint8_t *end = arg + arg_len;
        if (arg_len && bench_parse_i32_token(&q, end, &action) &&
            action >= 0 && action <= 2) {
            while (q < end && (*q == ' ' || *q == '\t')) ++q;
            bool args_ok = true;
            int32_t kib = 0;
            if (action == 2) {
                if (q < end && bench_parse_i32_token(&q, end, &kib)) {
                    while (q < end && (*q == ' ' || *q == '\t')) ++q;
                    args_ok = q == end && kib >= 64 && kib <= 600000;
                } else {
                    args_ok = false;
                }
            } else {
                args_ok = q == end;
            }
            if (args_ok) {
                ok = bench_enqueue_ex2(BENCH_CMD_MAPCTL, action, kib, 0, 0u);
            }
        }
    }
#endif
    if (!ok) return ESP_ERR_INVALID_ARG;
    response[0] = 'o';
    response[1] = 'k';
    *response_size = 2;
    return ESP_OK;
}

void flower_bench_set_probe_handler(flower_bench_probe_fn fn, void *user_ctx)
{
    s_probe_fn = fn;
    s_probe_ctx = user_ctx;
}

void flower_bench_init(void)
{
    atomic_store_explicit(&s_head, 0u, memory_order_relaxed);
    atomic_store_explicit(&s_tail, 0u, memory_order_relaxed);
    s_script_active = false;
    s_script_k = 0;
    s_hold_pending = false;
    s_hold_target_ms = 0;
    s_soak_active = false;
    s_soak_reset_pending = false;
    s_soak_mode = BENCH_SOAK_REST;
    s_soak_ticks_left = 0;
    s_soak_duration_ms = 0;
    s_soak_k = 0;
    if (s_rpc_registered) return;
    const esp_err_t err = esp_iris_rpc_register(BENCH_RPC_SERVICE_ID, BENCH_RPC_METHOD_ID,
                                                bench_rpc, NULL);
    if (err == ESP_OK) {
        s_rpc_registered = true;
    } else {
        ESP_LOGW(TAG, "flower_bench rpc register failed: %s", esp_err_to_name(err));
    }
}

void flower_bench_shutdown(void)
{
    if (s_rpc_registered) {
        (void)esp_iris_rpc_unregister(BENCH_RPC_SERVICE_ID, BENCH_RPC_METHOD_ID);
        s_rpc_registered = false;
    }
    s_script_active = false;
    s_hold_pending = false;
    s_soak_active = false;
    s_soak_reset_pending = false;
    s_soak_ticks_left = 0;
}

static void bench_apply_gesture(app_game_handle_t game, int32_t code)
{
    switch (code) {
    case BENCH_ACTION_SHAKE:
        (void)app_game_gesture_shake(game);
        break;
    case BENCH_ACTION_SWAY_UD:
        (void)app_game_gesture_sway(game, APP_SWAY_UP_DOWN);
        break;
    case BENCH_ACTION_SWAY_LR:
        (void)app_game_gesture_sway(game, APP_SWAY_LEFT_RIGHT);
        break;
    case BENCH_ACTION_TAP:
        (void)app_game_gesture_tap(game, BENCH_TAP_X, BENCH_TAP_Y);
        break;
    default:
        break;
    }
}

/* Freeze the script at the first tick whose design_t >= hold target. */
static bool bench_check_hold(app_game_handle_t game)
{
    if (!s_hold_pending) return false;
    app_game_snapshot_t snap = app_game_read(game);
    if (!snap.active || snap.paused) return false;
    if (snap.design_t * 1000.0f < (float)s_hold_target_ms) return false;
    app_game_set_paused(game, true);
    snap = app_game_read(game);
    s_hold_pending = false;
    ESP_LOGI(TAG, "flower_bench hold design_t_ms=%ld tick=%lu",
             (long)lroundf(snap.design_t * 1000.0f), (unsigned long)snap.tick);
    return true;
}

bool flower_bench_step(app_game_handle_t game)
{
    if (!game) return false;
    bool script_started = false;
    bool soak_started = false;
    bool probe_requested = false;
    bench_cmd_t cmd;
    while (bench_dequeue(&cmd)) {
        switch (cmd.type) {
        case BENCH_CMD_GESTURE:
            bench_apply_gesture(game, cmd.arg);
            flower_perf_set_armed(true);
            break;
        case BENCH_CMD_SCRIPT:
            app_game_reset(game);
            (void)app_game_gesture_shake(game);
            s_script_active = true;
            s_script_k = 0;
            s_soak_active = false;
            s_soak_reset_pending = false;
            s_soak_ticks_left = 0;
            script_started = true;
            flower_perf_reset();
            flower_perf_set_armed(true);
            ESP_LOGI(TAG, "flower_bench script_start");
            break;
        case BENCH_CMD_HOLD:
            s_hold_pending = true;
            s_hold_target_ms = (uint32_t)cmd.arg;
            flower_perf_set_armed(true);
            break;
        case BENCH_CMD_RESET:
            app_game_reset(game);
            s_script_active = false;
            s_hold_pending = false;
            s_soak_active = false;
            s_soak_reset_pending = false;
            s_soak_mode = BENCH_SOAK_REST;
            s_soak_ticks_left = 0;
            s_soak_k = 0;
            flower_perf_reset();
            break;
        case BENCH_CMD_PAUSE:
            app_game_set_paused(game, true);
            break;
        case BENCH_CMD_RESUME:
            app_game_set_paused(game, false);
            break;
        case BENCH_CMD_PERF:
            /* Dump only: arming belongs to script/hold/soak/gesture. Keeping
             * an auto-disarmed session unarmed prevents idle OFF frames from
             * accumulating after the dump. */
            flower_perf_emit_now();
            break;
        case BENCH_CMD_SOAK: {
            const uint32_t duration_ms = (uint32_t)cmd.arg;
            uint64_t ticks = ((uint64_t)duration_ms * 30u + 999u) / 1000u;
            if (!ticks) ticks = 1;
            app_game_reset(game);
            (void)app_game_gesture_shake(game);
            s_script_active = false;
            s_soak_active = true;
            s_soak_reset_pending = false;
            s_soak_mode = cmd.mode;
            s_soak_ticks_left = (uint32_t)ticks;
            s_soak_duration_ms = duration_ms;
            s_soak_k = 0;
            soak_started = true;
            flower_perf_reset();
            flower_perf_set_armed(true);
            if (cmd.mode == BENCH_SOAK_REST) {
                ESP_LOGI(TAG, "flower_bench soak_start ms=%lu ticks=%lu",
                         (unsigned long)duration_ms, (unsigned long)s_soak_ticks_left);
            } else {
                ESP_LOGI(TAG, "flower_bench soak_start ms=%lu ticks=%lu mode=%s",
                         (unsigned long)duration_ms, (unsigned long)s_soak_ticks_left,
                         cmd.mode == BENCH_SOAK_POST ? "post" : "ready");
            }
            break;
        }
        case BENCH_CMD_PROBE:
            probe_requested = true;
            break;
        case BENCH_CMD_IMU: {
            const bool fired = app_game_imu_sample(game,
                                                   (float)cmd.arg / 1000.0f,
                                                   (float)cmd.arg2 / 1000.0f,
                                                   (float)cmd.arg3 / 1000.0f);
            ESP_LOGI(TAG, "flower_bench imu x=%ld y=%ld z=%ld fired=%d",
                     (long)cmd.arg, (long)cmd.arg2, (long)cmd.arg3, fired ? 1 : 0);
            break;
        }
#if defined(ESP_PLATFORM)
        case BENCH_CMD_SWAYCFG:
            render_fast_sway_helper_config(cmd.arg, cmd.arg2, cmd.arg3);
            break;
        case BENCH_CMD_PRINPUT:
            flower_device_prerender_set_input_override(cmd.arg);
            ESP_LOGI(TAG, "flower_bench prinput mode=%d", (int)cmd.arg);
            break;
        case BENCH_CMD_MAPCTL: {
            const int32_t action = cmd.arg;
            bool ok = false;
            if (action == 0) {
                flower_device_prerender_prepare_unmap();
                ok = flower_device_data_unmap();
                ESP_LOGI(TAG, "flower_bench mapctl action=0 ok=%d", ok ? 1 : 0);
            } else if (action == 1) {
                ok = flower_device_data_remap_len(0);
                flower_device_prerender_rebind_mapping();
                ESP_LOGI(TAG, "flower_bench mapctl action=1 ok=%d", ok ? 1 : 0);
            } else if (action == 2) {
                ok = flower_device_data_remap_len((uint32_t)cmd.arg2 * 1024u);
                flower_device_prerender_rebind_mapping();
                ESP_LOGI(TAG, "flower_bench mapctl action=2 kib=%d ok=%d",
                         (int)cmd.arg2, ok ? 1 : 0);
            }
            break;
        }
#endif
        default:
            break;
        }
    }

    if (probe_requested) {
        if (s_script_active || s_hold_pending || s_soak_active ||
            script_started || soak_started) {
            ESP_LOGW(TAG, "flower_bench probe_busy");
        } else if (!s_probe_fn) {
            ESP_LOGW(TAG, "flower_bench probe_unavailable");
        } else {
            ESP_LOGI(TAG, "flower_bench probe_start");
            const bool probe_ok = s_probe_fn(game, s_probe_ctx);
            app_game_reset(game);
            s_script_active = false;
            s_hold_pending = false;
            s_soak_active = false;
            s_soak_reset_pending = false;
            s_soak_ticks_left = 0;
            ESP_LOGI(TAG, "flower_bench probe_done ok=%d", probe_ok ? 1 : 0);
            return true;
        }
    }

    if (s_script_active) {
        app_game_snapshot_t snap = app_game_read(game);
        if (script_started) {
            /* k = 0: reset + shake only, no app_game_update this callback. */
            (void)bench_check_hold(game);
            return true;
        }
        if (snap.paused) return true;
        if (bench_check_hold(game)) return true;
        app_game_update(game);
        s_script_k++;
        if (s_script_k == 121u) {
            bench_apply_gesture(game, BENCH_ACTION_SHAKE);
        } else if (s_script_k == 171u) {
            bench_apply_gesture(game, BENCH_ACTION_SWAY_UD);
        } else if (s_script_k == 207u) {
            bench_apply_gesture(game, BENCH_ACTION_SWAY_LR);
        } else if (s_script_k == 247u) {
            bench_apply_gesture(game, BENCH_ACTION_TAP);
        }
        (void)bench_check_hold(game);
        if (s_script_k >= BENCH_SCRIPT_LAST_K) {
            s_script_active = false;
            s_hold_pending = false;
            ESP_LOGI(TAG, "flower_bench script_done");
        }
        return true;
    }
    if (s_soak_active) {
        if (soak_started) {
            /* k = 0: reset + shake only, no app_game_update this callback. */
            (void)bench_check_hold(game);
            return true;
        }
        if (s_soak_reset_pending) {
            app_game_reset(game);
            s_soak_active = false;
            s_soak_reset_pending = false;
            s_hold_pending = false;
            const app_game_snapshot_t snap = app_game_read(game);
            if (s_soak_mode == BENCH_SOAK_REST) {
                ESP_LOGI(TAG, "flower_bench soak_done ms=%lu tick=%lu phase=%s",
                         (unsigned long)s_soak_duration_ms, (unsigned long)snap.tick,
                         app_game_phase_name(snap.phase));
            } else {
                ESP_LOGI(TAG, "flower_bench soak_done ms=%lu tick=%lu phase=%s mode=%s",
                         (unsigned long)s_soak_duration_ms, (unsigned long)snap.tick,
                         app_game_phase_name(snap.phase),
                         s_soak_mode == BENCH_SOAK_POST ? "post" : "ready");
            }
            s_soak_mode = BENCH_SOAK_REST;
            return true;
        }
        app_game_snapshot_t snap = app_game_read(game);
        if (snap.paused) return true;
        if (bench_check_hold(game)) return true;
        app_game_update(game);
        s_soak_k++;
        if (s_soak_mode != BENCH_SOAK_REST) {
            if (s_soak_k == 121u) {
                bench_apply_gesture(game, BENCH_ACTION_SHAKE);
            } else if (s_soak_mode == BENCH_SOAK_POST && s_soak_k == 171u) {
                bench_apply_gesture(game, BENCH_ACTION_SWAY_UD);
            } else if (s_soak_mode == BENCH_SOAK_POST && s_soak_k == 207u) {
                bench_apply_gesture(game, BENCH_ACTION_SWAY_LR);
            }
        }
        if (s_soak_ticks_left > 0u) s_soak_ticks_left--;
        if (s_soak_ticks_left == 0u) s_soak_reset_pending = true;
        return true;
    }
    if (script_started || soak_started) return true;
    if (s_hold_pending) {
        if (bench_check_hold(game)) return true;
    }
    return false;
}
