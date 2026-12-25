#ifndef H24_MISSION_H
#define H24_MISSION_H

#include <stdbool.h>
#include <stdint.h>

/* 2024 H 题四任务可调几何与阈值宏（适配 2026 椭圆赛道：直道 1500 mm、半径 500 mm）。 */
#define H24_STRAIGHT_MM           1500.0f
#define H24_RADIUS_MM             500.0f
#define H24_DIAG_ANGLE_DEG        33.69f   /* atan2(1000, 1500) */
#define H24_DIAG_BLIND_MM         1350.0f
#define H24_DIAG_MAX_MM           1850.0f
#define H24_ARC_EXIT_MIN_MM       1200.0f
#define H24_ARC_EXIT_YAW_TOL_DEG  5.0f
#define H24_ALIGN_TOL_DEG         4.0f
#define H24_ALIGN_TIMEOUT_MS      1200U
#define H24_LINE_DEBOUNCE_MS      15.0f
#define H24_INDICATOR_PULSE_MS    150U
#define H24_DEFAULT_SPEED_CMS     32U
#define H24_MIN_SPEED_CMS         15U
#define H24_MAX_SPEED_CMS         45U
#define H24_CURVE_TRIM_PRESET_RPM 12.0f
#define H24_STRAIGHT_DECEL_MM     300.0f
#define H24_STRAIGHT_CREEP_CMS    8.0f
#define H24_IMU_FAIL_STREAK_LIMIT 3U

typedef enum {
    H24_STATE_IDLE = 0,
    H24_STATE_RUNNING = 1,
    H24_STATE_DONE = 2,
    H24_STATE_FAILED = 3,
    H24_STATE_ABORTED = 4,
} H24State;

typedef enum {
    H24_SUB_IDLE = 0,
    H24_SUB_STRAIGHT = 1,
    H24_SUB_ALIGN = 2,
    H24_SUB_DIAG = 3,
    H24_SUB_ARC = 4,
} H24SubState;

typedef enum {
    H24_FAIL_NONE = 0,
    H24_FAIL_IMU = 1,
    H24_FAIL_TIMEOUT = 2,
    H24_FAIL_STOPPED = 3,
} H24FailReason;

typedef struct {
    H24State state;
    H24SubState sub_state;
    H24FailReason fail_reason;
    uint8_t task_id;       /* 1..4 */
    uint8_t speed_cms;     /* 15..45 */
    uint8_t leg_index;     /* 0..3 within current lap */
    uint8_t lap_index;     /* 0..laps_target-1 */
    uint8_t laps_target;   /* 1 or 4 */
    uint8_t vertex_count;  /* 1 / 4 / 4 / 16 */
    uint8_t imu_fail_streak;
    float yaw0_deg;
    float target_yaw_deg;
    float seg_start_dist_mm;
    float line_detect_ms;
    float lost_ms;
    float curve_trim_preset_rpm;
    uint32_t task_start_us;
    uint32_t task_timeout_us;
    uint32_t sub_start_us;
    uint32_t pulse_until_ms;
} H24Mission;

typedef struct {
    float dist_mm;
    float yaw_deg;
    float gz_dps;
    bool imu_valid;
    uint8_t gray_active_count;
    float gray_pos;        /* [-3.5, +3.5], 0 = centered */
    float dt_s;
    uint32_t now_us;
    bool heading_invert;
} H24Input;

typedef struct {
    float target_rpm_a;
    float target_rpm_b;
    float curve_trim_preset_rpm;
    bool brake;
    bool vertex_pulse;     /* 1-tick edge when a vertex is reached */
    bool indicator_on;     /* non-blocking 150 ms pulse state */
    bool active;
} H24Output;

void H24_Init(H24Mission *m);
bool H24_Start(H24Mission *m, uint8_t task_id, uint8_t speed_cms,
               float yaw_deg, float dist_mm, bool imu_ready, uint32_t now_us);
void H24_Stop(H24Mission *m, H24FailReason reason);
bool H24_IsRunning(const H24Mission *m);
void H24_Step(H24Mission *m, const H24Input *in, H24Output *out);

#endif
