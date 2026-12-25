#ifndef BALL_BALANCE_H
#define BALL_BALANCE_H

#include <stdbool.h>
#include <stdint.h>

#define BALL_BALANCE_HALF_LEN_MM        125.0f
#define BALL_BALANCE_DEFAULT_KP         0.08f
#define BALL_BALANCE_DEFAULT_KI         0.012f
#define BALL_BALANCE_DEFAULT_KD         0.035f
#define BALL_BALANCE_DEFAULT_KFF        1.0f
#define BALL_BALANCE_DEFAULT_KTILT      1.0f
#define BALL_BALANCE_DEFAULT_LIMIT_CDEG 1000
#define BALL_BALANCE_MAX_LIMIT_CDEG     2500
#define BALL_BALANCE_MIN_LIMIT_CDEG     100
#define BALL_BALANCE_INTEGRAL_LIMIT_DEG 2.0f
#define BALL_BALANCE_INTEGRAL_ERR_MM    40.0f
#define BALL_BALANCE_INTEGRAL_VEL_MMS   60.0f
#define BALL_BALANCE_MAX_ACCEL_MPS2     6.0f
#define BALL_BALANCE_MAX_VEL_MMS        1500.0f
#define BALL_BALANCE_MIN_VIS_DT_S       0.005f
#define BALL_BALANCE_VEL_ALPHA          0.35f
#define BALL_BALANCE_ACCEL_ALPHA        0.35f
#define BALL_BALANCE_RAMP_CDEG_S        2000.0f
#define BALL_BALANCE_GRAVITY_MPS2       9.80665f

typedef struct {
    float kp;           /* deg/mm */
    float ki;           /* deg/(mm*s), active in fine settle band only */
    float kd;           /* deg/(mm/s) */
    float k_ff;         /* chassis acceleration feedforward gain */
    float k_tilt;       /* chassis tilt isolation gain */
    int32_t limit_cdeg; /* 100..2500 cdeg */
    uint8_t axis;       /* 0=longitudinal, 1=lateral */
    int8_t sign;        /* actuator polarity: +1 or -1 */
    int8_t cam_sign;    /* camera axis polarity: +1 or -1 (0 defaults to +1) */
} BallBalanceConfig;

typedef struct {
    float pos_mm;
    bool vis_valid;
    bool vis_is_new_frame;
    float vis_dt_s;
    float speed_cms;
    float gyro_z_dps;
    float pitch_deg;
    float roll_deg;
    bool imu_valid;
    float dt_s;
    float accel_x_mps2;     /* optional IMU gravity-removed linear accel along X */
    bool has_linear_accel;  /* true when accel_x_mps2 is provided */
} BallBalanceInput;

typedef struct {
    BallBalanceConfig config;
    bool enabled;
    bool prev_vis_valid;
    bool have_prev_speed;
    bool have_imu_accel;
    float target_mm;
    float prev_pos_mm;
    float vel_filt_mm_s;
    float integral_deg;
    float prev_speed_mps;
    float accel_filt_mps2;
    float imu_accel_filt_mps2;
    int32_t cmd_cdeg;
    float cmd_deg_f;
    float last_theta_pd_deg;
    float last_theta_ff_deg;
    float last_theta_tilt_deg;
} BallBalance;

void BallBalance_Init(BallBalance *bb, const BallBalanceConfig *cfg);
bool BallBalance_SetConfig(BallBalance *bb, const BallBalanceConfig *cfg);
void BallBalance_SetEnabled(BallBalance *bb, bool enable);
bool BallBalance_SetTargetMm(BallBalance *bb, float target_mm);
int32_t BallBalance_Step(BallBalance *bb, const BallBalanceInput *in);

#endif
