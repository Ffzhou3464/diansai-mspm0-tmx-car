#ifdef BALL_BALANCE_HOST_TEST
#include "ball_balance.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_defaults_and_enable_safety(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    assert(!bb.enabled);
    assert(bb.cmd_cdeg == 0);
    assert(fabsf(bb.config.kp - 0.08f) < 1e-6f);
    assert(fabsf(bb.config.kd - 0.035f) < 1e-6f);
    assert(bb.config.limit_cdeg == 1000);
    assert(bb.config.axis == 0U);
    assert(bb.config.sign == 1);
    assert(bb.config.cam_sign == 1);

    BallBalanceInput in = {
        .pos_mm = 50.0f,
        .vis_valid = true,
        .dt_s = 0.02f,
    };
    assert(BallBalance_Step(&bb, &in) == 0);
    assert(bb.cmd_cdeg == 0);

    BallBalance_SetEnabled(&bb, true);
    assert(bb.enabled);
    assert(bb.cmd_cdeg == 0);
}

static void test_pd_direction_and_clamp(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    BallBalance_SetEnabled(&bb, true);

    /* Ball at +50 mm, target 0 mm -> negative tilt to roll back toward 0. */
    BallBalanceInput in = {
        .pos_mm = 50.0f,
        .vis_valid = true,
        .dt_s = 0.02f,
    };
    int32_t cmd1 = BallBalance_Step(&bb, &in);
    assert(cmd1 < 0);
    assert(cmd1 == -400); /* 0.08 * (-50) = -4.00 deg = -400 cdeg */

    /* Ball moving rapidly in + direction (+100 mm/s) -> stronger negative damping. */
    in.pos_mm = 52.0f;
    int32_t cmd2 = BallBalance_Step(&bb, &in);
    assert(cmd2 < cmd1);

    /* Extreme error clamps to +-1000 cdeg (+-10.0 deg). */
    BallBalanceConfig cfg = bb.config;
    cfg.kp = 0.5f;
    assert(BallBalance_SetConfig(&bb, &cfg));
    in.pos_mm = 120.0f;
    int32_t clamped_neg = BallBalance_Step(&bb, &in);
    assert(clamped_neg == -1000);

    in.pos_mm = -120.0f;
    int32_t clamped_pos = BallBalance_Step(&bb, &in);
    assert(clamped_pos == 1000);
}

static void test_lost_ball_smooth_return(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    BallBalance_SetEnabled(&bb, true);

    BallBalanceInput in = {
        .pos_mm = 100.0f,
        .vis_valid = true,
        .dt_s = 0.02f,
    };
    int32_t cmd = BallBalance_Step(&bb, &in);
    assert(cmd == -800); /* -8.00 deg */

    /* Lose ball -> ramp back smoothly toward 0 cdeg. */
    in.vis_valid = false;
    int32_t prev = cmd;
    for (int i = 0; i < 30; ++i) {
        int32_t cur = BallBalance_Step(&bb, &in);
        assert(cur >= prev && cur <= 0);
        prev = cur;
    }
    assert(prev == 0);
}

static void test_longitudinal_accel_feedforward(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    BallBalance_SetEnabled(&bb, true);

    /* First frame establishes speed baseline (0 cm/s). */
    BallBalanceInput in = {
        .pos_mm = 0.0f,
        .vis_valid = true,
        .speed_cms = 0.0f,
        .dt_s = 0.02f,
    };
    (void)BallBalance_Step(&bb, &in);

    /* Accelerate forward (+100 cm/s in 0.02 s -> +50 m/s^2 raw, filtered 17.5 m/s^2).
     * Ball lags backward (-pos), so beam front tilts DOWN (+theta_ff > 0). */
    in.speed_cms = 100.0f;
    int32_t cmd = BallBalance_Step(&bb, &in);
    assert(bb.last_theta_ff_deg > 10.0f);
    assert(cmd == 1000);
}

static void test_lateral_centrifugal_feedforward(void)
{
    BallBalance bb;
    BallBalanceConfig cfg = {
        .kp = 0.08f,
        .kd = 0.035f,
        .k_ff = 1.0f,
        .k_tilt = 1.0f,
        .limit_cdeg = 1000,
        .axis = 1U,
        .sign = 1,
        .cam_sign = 1,
    };
    BallBalance_Init(&bb, &cfg);
    BallBalance_SetEnabled(&bb, true);

    /* v = 1.0 m/s (100 cm/s), gyro_z = 90 deg/s (~1.5708 rad/s) -> a_lat ~1.57 m/s^2. */
    BallBalanceInput in = {
        .pos_mm = 0.0f,
        .vis_valid = true,
        .speed_cms = 100.0f,
        .gyro_z_dps = 90.0f,
        .imu_valid = true,
        .dt_s = 0.02f,
    };
    int32_t cmd = BallBalance_Step(&bb, &in);
    /* +atan2(1.5708, 9.80665) * 57.29578 ~ +9.10 deg -> +910 cdeg */
    assert(cmd > 850 && cmd < 960);
}

static void test_camera_and_actuator_polarity_decoupled(void)
{
    BallBalance bb;
    BallBalanceConfig cfg = {
        .kp = 0.08f,
        .kd = 0.035f,
        .k_ff = 0.0f,
        .k_tilt = 1.0f,
        .limit_cdeg = 1000,
        .axis = 0U,
        .sign = -1,     /* reversed stepper wiring */
        .cam_sign = -1, /* reversed camera mounting */
    };
    BallBalance_Init(&bb, &cfg);
    BallBalance_SetEnabled(&bb, true);

    /* Camera sees -50 mm with cam_sign=-1 -> physical pos=+50 mm -> theta_pd=-4 deg.
     * Chassis pitch +5 deg -> theta_tilt=-5 deg. Sum=-9 deg.
     * Stepper sign=-1 -> cmd=+900 cdeg. */
    BallBalanceInput in = {
        .pos_mm = -50.0f,
        .vis_valid = true,
        .pitch_deg = 5.0f,
        .imu_valid = true,
        .dt_s = 0.02f,
    };
    int32_t cmd = BallBalance_Step(&bb, &in);
    assert(bb.last_theta_pd_deg < -3.9f && bb.last_theta_pd_deg > -4.1f);
    assert(bb.last_theta_tilt_deg < -4.9f && bb.last_theta_tilt_deg > -5.1f);
    assert(cmd == 900);
}

static void test_visual_new_frame_velocity_dt(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    BallBalance_SetEnabled(&bb, true);

    BallBalanceInput in = {
        .pos_mm = 0.0f, .vis_valid = true, .vis_is_new_frame = true, .vis_dt_s = 0.05f, .dt_s = 0.02f,
    };
    (void)BallBalance_Step(&bb, &in);
    /* Stale repeat frame must not change velocity estimate. */
    in.vis_is_new_frame = false;
    (void)BallBalance_Step(&bb, &in);
    assert(fabsf(bb.vel_filt_mm_s) < 1e-6f);
    /* New frame after 0.05 s moves +5 mm -> raw 100 mm/s, filtered 35 mm/s. */
    in.pos_mm = 5.0f;
    in.vis_is_new_frame = true;
    in.vis_dt_s = 0.05f;
    (void)BallBalance_Step(&bb, &in);
    assert(fabsf(bb.vel_filt_mm_s - 35.0f) < 1e-3f);
}

static void test_chassis_tilt_isolation(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    BallBalance_SetEnabled(&bb, true);

    /* Axis 0 uses pitch_deg: chassis pitched +5.0 deg -> beam compensates -5.0 deg. */
    BallBalanceInput in = {
        .pos_mm = 0.0f,
        .vis_valid = true,
        .pitch_deg = 5.0f,
        .roll_deg = -7.0f,
        .imu_valid = true,
        .dt_s = 0.02f,
    };
    int32_t cmd = BallBalance_Step(&bb, &in);
    assert(cmd == -500);

    /* Axis 1 uses roll_deg: chassis rolled -7.0 deg -> beam compensates +7.0 deg. */
    BallBalanceConfig cfg = bb.config;
    cfg.axis = 1U;
    assert(BallBalance_SetConfig(&bb, &cfg));
    cmd = BallBalance_Step(&bb, &in);
    assert(cmd == 700);
}

static void test_fine_band_integral_eliminates_steady_error(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    BallBalance_SetEnabled(&bb, true);
    assert(bb.config.ki > 0.0f);

    /* Constant small steady-state offset (+15 mm within fine band <= 40 mm). */
    BallBalanceInput in = {
        .pos_mm = 15.0f,
        .vis_valid = true,
        .vis_is_new_frame = true,
        .vis_dt_s = 0.02f,
        .dt_s = 0.02f,
    };
    int32_t first = BallBalance_Step(&bb, &in);
    int32_t last = first;
    for (int i = 0; i < 100; ++i) {
        last = BallBalance_Step(&bb, &in);
    }
    /* Negative integral accumulates to push ball back toward 0, bounded by +-2 deg. */
    assert(bb.integral_deg < -0.3f && bb.integral_deg >= -BALL_BALANCE_INTEGRAL_LIMIT_DEG);
    assert(last < first);

    /* Losing vision resets integral cleanly. */
    in.vis_valid = false;
    (void)BallBalance_Step(&bb, &in);
    assert(fabsf(bb.integral_deg) < 1e-6f);
}

static void test_imu_linear_accel_feedforward_fusion(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    BallBalance_SetEnabled(&bb, true);

    /* Even on the first frame (encoder speed still 0), IMU linear accel triggers feedforward. */
    BallBalanceInput in = {
        .pos_mm = 0.0f,
        .vis_valid = true,
        .speed_cms = 0.0f,
        .imu_valid = true,
        .accel_x_mps2 = 2.0f,
        .has_linear_accel = true,
        .dt_s = 0.01f,
    };
    int32_t cmd = BallBalance_Step(&bb, &in);
    /* 0.70 * 2.0 = 1.4 m/s^2 -> atan2(1.4, 9.80665) ~ +8.12 deg -> ~+812 cdeg */
    assert(bb.last_theta_ff_deg > 7.5f && bb.last_theta_ff_deg < 8.8f);
    assert(cmd > 750 && cmd < 880);
}

static void test_velocity_spike_clamp_protects_d_term(void)
{
    BallBalance bb;
    BallBalance_Init(&bb, NULL);
    BallBalance_SetEnabled(&bb, true);

    BallBalanceInput in = {
        .pos_mm = 0.0f,
        .vis_valid = true,
        .vis_is_new_frame = true,
        .vis_dt_s = 0.005f,
        .dt_s = 0.005f,
    };
    (void)BallBalance_Step(&bb, &in);
    /* Huge 100 mm jump in 0.005 s (20000 mm/s raw) must be clamped to 1500 mm/s. */
    in.pos_mm = 100.0f;
    (void)BallBalance_Step(&bb, &in);
    assert(bb.vel_filt_mm_s <= BALL_BALANCE_VEL_ALPHA * BALL_BALANCE_MAX_VEL_MMS + 1e-3f);
    assert(bb.vel_filt_mm_s >= BALL_BALANCE_VEL_ALPHA * BALL_BALANCE_MAX_VEL_MMS - 1e-3f);
}

int main(void)
{
    test_defaults_and_enable_safety();
    test_pd_direction_and_clamp();
    test_lost_ball_smooth_return();
    test_longitudinal_accel_feedforward();
    test_lateral_centrifugal_feedforward();
    test_chassis_tilt_isolation();
    test_camera_and_actuator_polarity_decoupled();
    test_visual_new_frame_velocity_dt();
    test_fine_band_integral_eliminates_steady_error();
    test_imu_linear_accel_feedforward_fusion();
    test_velocity_spike_clamp_protects_d_term();
    puts("test_ball_balance PASS");
    return 0;
}
#endif
