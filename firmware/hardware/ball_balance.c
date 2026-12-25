#include "ball_balance.h"
#include <math.h>
#include <string.h>

#define BALL_DEG_TO_RAD 0.01745329251994329577f
#define BALL_RAD_TO_DEG 57.2957795130823208768f

static BallBalanceConfig default_config(void)
{
    return (BallBalanceConfig){
        .kp = BALL_BALANCE_DEFAULT_KP,
        .ki = BALL_BALANCE_DEFAULT_KI,
        .kd = BALL_BALANCE_DEFAULT_KD,
        .k_ff = BALL_BALANCE_DEFAULT_KFF,
        .k_tilt = BALL_BALANCE_DEFAULT_KTILT,
        .limit_cdeg = BALL_BALANCE_DEFAULT_LIMIT_CDEG,
        .axis = 0U,
        .sign = 1,
        .cam_sign = 1,
    };
}

static bool config_valid(const BallBalanceConfig *cfg)
{
    if (!cfg) return false;
    if (!isfinite(cfg->kp) || cfg->kp < 0.0f) return false;
    if (!isfinite(cfg->ki) || cfg->ki < 0.0f) return false;
    if (!isfinite(cfg->kd) || cfg->kd < 0.0f) return false;
    if (!isfinite(cfg->k_ff) || cfg->k_ff < 0.0f) return false;
    if (!isfinite(cfg->k_tilt) || cfg->k_tilt < 0.0f) return false;
    if (cfg->limit_cdeg < BALL_BALANCE_MIN_LIMIT_CDEG ||
        cfg->limit_cdeg > BALL_BALANCE_MAX_LIMIT_CDEG) return false;
    if (cfg->axis > 1U) return false;
    if (cfg->sign != 1 && cfg->sign != -1) return false;
    if (cfg->cam_sign != 0 && cfg->cam_sign != 1 && cfg->cam_sign != -1) return false;
    return true;
}

static float clamp_f(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

void BallBalance_Init(BallBalance *bb, const BallBalanceConfig *cfg)
{
    if (!bb) return;
    memset(bb, 0, sizeof *bb);
    bb->config = config_valid(cfg) ? *cfg : default_config();
    if (bb->config.cam_sign == 0) bb->config.cam_sign = 1;
}

bool BallBalance_SetConfig(BallBalance *bb, const BallBalanceConfig *cfg)
{
    if (!bb || !config_valid(cfg)) return false;
    bb->config = *cfg;
    if (bb->config.cam_sign == 0) bb->config.cam_sign = 1;
    return true;
}

void BallBalance_SetEnabled(BallBalance *bb, bool enable)
{
    if (!bb) return;
    if (enable && !bb->enabled) {
        bb->enabled = true;
        bb->prev_vis_valid = false;
        bb->have_prev_speed = false;
        bb->have_imu_accel = false;
        bb->vel_filt_mm_s = 0.0f;
        bb->integral_deg = 0.0f;
        bb->accel_filt_mps2 = 0.0f;
        bb->imu_accel_filt_mps2 = 0.0f;
        bb->cmd_cdeg = 0;
        bb->cmd_deg_f = 0.0f;
        bb->last_theta_pd_deg = 0.0f;
        bb->last_theta_ff_deg = 0.0f;
        bb->last_theta_tilt_deg = 0.0f;
    } else if (!enable) {
        bb->enabled = false;
        bb->prev_vis_valid = false;
        bb->have_prev_speed = false;
        bb->have_imu_accel = false;
        bb->vel_filt_mm_s = 0.0f;
        bb->integral_deg = 0.0f;
        bb->accel_filt_mps2 = 0.0f;
        bb->imu_accel_filt_mps2 = 0.0f;
        bb->cmd_cdeg = 0;
        bb->cmd_deg_f = 0.0f;
    }
}

bool BallBalance_SetTargetMm(BallBalance *bb, float target_mm)
{
    if (!bb || !isfinite(target_mm)) return false;
    if (target_mm < -BALL_BALANCE_HALF_LEN_MM || target_mm > BALL_BALANCE_HALF_LEN_MM) {
        return false;
    }
    bb->target_mm = target_mm;
    return true;
}

int32_t BallBalance_Step(BallBalance *bb, const BallBalanceInput *in)
{
    if (!bb || !in) return 0;
    if (!bb->enabled) {
        bb->prev_vis_valid = false;
        return bb->cmd_cdeg;
    }

    const float dt_s = (isfinite(in->dt_s) && in->dt_s > 0.001f) ? in->dt_s : 0.02f;
    const float v_mps = isfinite(in->speed_cms) ? (in->speed_cms * 0.01f) : 0.0f;

    float a_beam = 0.0f;
    if (bb->config.axis == 0U) {
        if (bb->have_prev_speed) {
            const float raw_accel = (v_mps - bb->prev_speed_mps) / dt_s;
            bb->accel_filt_mps2 += BALL_BALANCE_ACCEL_ALPHA * (raw_accel - bb->accel_filt_mps2);
        } else {
            bb->accel_filt_mps2 = 0.0f;
            bb->have_prev_speed = true;
        }
        bb->prev_speed_mps = v_mps;
        if (in->has_linear_accel && in->imu_valid && isfinite(in->accel_x_mps2)) {
            const float clamped_imu = clamp_f(in->accel_x_mps2,
                                              -BALL_BALANCE_MAX_ACCEL_MPS2,
                                              BALL_BALANCE_MAX_ACCEL_MPS2);
            if (!bb->have_imu_accel) {
                bb->imu_accel_filt_mps2 = clamped_imu;
                bb->have_imu_accel = true;
            } else {
                bb->imu_accel_filt_mps2 +=
                    BALL_BALANCE_ACCEL_ALPHA * (clamped_imu - bb->imu_accel_filt_mps2);
            }
            const float enc_clamped = clamp_f(bb->accel_filt_mps2,
                                              -BALL_BALANCE_MAX_ACCEL_MPS2,
                                              BALL_BALANCE_MAX_ACCEL_MPS2);
            a_beam = 0.70f * bb->imu_accel_filt_mps2 + 0.30f * enc_clamped;
        } else {
            bb->have_imu_accel = false;
            a_beam = bb->accel_filt_mps2;
        }
    } else {
        const float gz_rad_s = (in->imu_valid && isfinite(in->gyro_z_dps))
            ? (in->gyro_z_dps * BALL_DEG_TO_RAD)
            : 0.0f;
        a_beam = v_mps * gz_rad_s;
    }

    /* Forward chassis acceleration (+a_beam) throws ball backward (-pos),
     * so beam front tilts DOWN (+theta_ff) to cancel inertial force. */
    const float theta_ff = bb->config.k_ff *
                           (atan2f(a_beam, BALL_BALANCE_GRAVITY_MPS2) * BALL_RAD_TO_DEG);

    /* In IMU FLU frame, +pitch_deg is nose-down (which rolls the ball toward +pos),
     * so beam front tilts UP (-theta_tilt) relative to chassis to stay level. */
    float chassis_tilt_deg = 0.0f;
    if (in->imu_valid) {
        chassis_tilt_deg = (bb->config.axis == 0U) ? in->pitch_deg : in->roll_deg;
        if (!isfinite(chassis_tilt_deg)) chassis_tilt_deg = 0.0f;
    }
    const float theta_tilt = -bb->config.k_tilt * chassis_tilt_deg;

    float theta_pd = 0.0f;
    if (!in->vis_valid || !isfinite(in->pos_mm)) {
        bb->prev_vis_valid = false;
        bb->integral_deg = 0.0f;
        const float max_step_deg = (BALL_BALANCE_RAMP_CDEG_S * 0.01f) * dt_s;
        if (bb->cmd_deg_f > max_step_deg) {
            bb->cmd_deg_f -= max_step_deg;
        } else if (bb->cmd_deg_f < -max_step_deg) {
            bb->cmd_deg_f += max_step_deg;
        } else {
            bb->cmd_deg_f = 0.0f;
        }
    } else {
        const float cam_pol = (bb->config.cam_sign == -1) ? -1.0f : 1.0f;
        const float pos_eff_mm = cam_pol * in->pos_mm;
        const bool had_prev_vis = bb->prev_vis_valid;
        const bool use_new_frame_dt = (in->vis_dt_s > 0.0f);
        if (had_prev_vis) {
            if (!use_new_frame_dt || in->vis_is_new_frame) {
                const float vel_dt = use_new_frame_dt
                    ? ((isfinite(in->vis_dt_s) && in->vis_dt_s >= BALL_BALANCE_MIN_VIS_DT_S) ? in->vis_dt_s : dt_s)
                    : dt_s;
                const float raw_vel = clamp_f((pos_eff_mm - bb->prev_pos_mm) / vel_dt,
                                              -BALL_BALANCE_MAX_VEL_MMS,
                                              BALL_BALANCE_MAX_VEL_MMS);
                bb->vel_filt_mm_s += BALL_BALANCE_VEL_ALPHA * (raw_vel - bb->vel_filt_mm_s);
                bb->prev_pos_mm = pos_eff_mm;
            }
        } else {
            bb->vel_filt_mm_s = 0.0f;
            bb->prev_pos_mm = pos_eff_mm;
        }
        bb->prev_vis_valid = true;

        const float err_mm = bb->target_mm - pos_eff_mm;
        if (bb->config.ki > 0.0f && had_prev_vis &&
            fabsf(err_mm) <= BALL_BALANCE_INTEGRAL_ERR_MM &&
            fabsf(bb->vel_filt_mm_s) <= BALL_BALANCE_INTEGRAL_VEL_MMS) {
            bb->integral_deg = clamp_f(bb->integral_deg + bb->config.ki * err_mm * dt_s,
                                       -BALL_BALANCE_INTEGRAL_LIMIT_DEG,
                                       BALL_BALANCE_INTEGRAL_LIMIT_DEG);
        } else if (bb->integral_deg != 0.0f) {
            const float decay = clamp_f(1.0f - 2.0f * dt_s, 0.0f, 1.0f);
            bb->integral_deg *= decay;
        }

        theta_pd = bb->config.kp * err_mm + bb->integral_deg -
                   bb->config.kd * bb->vel_filt_mm_s;
        const float limit_deg = (float)bb->config.limit_cdeg * 0.01f;
        const float raw_cmd_deg = (float)bb->config.sign * (theta_pd + theta_ff + theta_tilt);
        bb->cmd_deg_f = clamp_f(raw_cmd_deg, -limit_deg, limit_deg);
    }

    bb->last_theta_pd_deg = theta_pd;
    bb->last_theta_ff_deg = theta_ff;
    bb->last_theta_tilt_deg = theta_tilt;

    const float cdeg_f = bb->cmd_deg_f * 100.0f;
    int32_t cdeg = (int32_t)(cdeg_f + (cdeg_f < 0.0f ? -0.5f : 0.5f));
    if (cdeg > bb->config.limit_cdeg) cdeg = bb->config.limit_cdeg;
    if (cdeg < -bb->config.limit_cdeg) cdeg = -bb->config.limit_cdeg;
    bb->cmd_cdeg = cdeg;
    return bb->cmd_cdeg;
}
