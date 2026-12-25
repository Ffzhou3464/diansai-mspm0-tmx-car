#include "h24_mission.h"

#include <math.h>
#include <string.h>

#define H24_PI 3.14159265358979323846f
#define H24_WHEEL_CIRC_MM (H24_PI * 65.0f)

/* 已核对天猛星极性 (motor.c:1538, motion.c:395)：
 * heading_invert == false 时，右轮(B)快于左轮(A)产生左转(CCW)，yaw 为正。 */
static float wrap_deg_180(float deg)
{
    float w = fmodf(deg + 180.0f, 360.0f);
    if (w < 0.0f) w += 360.0f;
    return w - 180.0f;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float cms_to_rpm(float cms)
{
    return cms * (600.0f / H24_WHEEL_CIRC_MM);
}

static void trigger_vertex(H24Mission *m, uint32_t now_us, H24Output *out)
{
    ++m->vertex_count;
    m->pulse_until_ms = (now_us / 1000U) + H24_INDICATOR_PULSE_MS;
    if (out) out->vertex_pulse = true;
}

static void enter_sub(H24Mission *m, H24SubState sub, float target_yaw_deg,
                      float dist_mm, uint32_t now_us, float preset_trim)
{
    m->sub_state = sub;
    m->target_yaw_deg = target_yaw_deg;
    m->seg_start_dist_mm = dist_mm;
    m->sub_start_us = now_us;
    m->line_detect_ms = 0.0f;
    m->lost_ms = 0.0f;
    m->curve_trim_preset_rpm = preset_trim;
}

static void advance_leg(H24Mission *m, float dist_mm, uint32_t now_us, H24Output *out)
{
    trigger_vertex(m, now_us, out);
    if (m->task_id == 1U) {
        m->state = H24_STATE_DONE;
        m->sub_state = H24_SUB_IDLE;
        return;
    }
    ++m->leg_index;
    if (m->task_id == 2U) {
        if (m->leg_index == 1U) {
            enter_sub(m, H24_SUB_ARC, m->yaw0_deg + 180.0f, dist_mm, now_us,
                      H24_CURVE_TRIM_PRESET_RPM);
        } else if (m->leg_index == 2U) {
            enter_sub(m, H24_SUB_STRAIGHT, m->yaw0_deg + 180.0f, dist_mm, now_us, 0.0f);
        } else if (m->leg_index == 3U) {
            enter_sub(m, H24_SUB_ARC, m->yaw0_deg, dist_mm, now_us,
                      H24_CURVE_TRIM_PRESET_RPM);
        } else {
            m->state = H24_STATE_DONE;
            m->sub_state = H24_SUB_IDLE;
        }
        return;
    }
    /* Task 3 (1 lap) & Task 4 (4 laps): A->C diag, C->B right arc, B->D diag, D->A left arc */
    if (m->leg_index == 1U) {
        enter_sub(m, H24_SUB_ARC, m->yaw0_deg + 180.0f, dist_mm, now_us,
                  -H24_CURVE_TRIM_PRESET_RPM); /* 预置左转/CCW */
    } else if (m->leg_index == 2U) {
        enter_sub(m, H24_SUB_ALIGN, m->yaw0_deg - (180.0f - H24_DIAG_ANGLE_DEG),
                  dist_mm, now_us, 0.0f);
    } else if (m->leg_index == 3U) {
        enter_sub(m, H24_SUB_ARC, m->yaw0_deg, dist_mm, now_us,
                  H24_CURVE_TRIM_PRESET_RPM); /* 预置右转/CW */
    } else {
        ++m->lap_index;
        if (m->lap_index >= m->laps_target) {
            m->state = H24_STATE_DONE;
            m->sub_state = H24_SUB_IDLE;
        } else {
            m->leg_index = 0U;
            enter_sub(m, H24_SUB_ALIGN, m->yaw0_deg - H24_DIAG_ANGLE_DEG,
                      dist_mm, now_us, 0.0f);
        }
    }
}

void H24_Init(H24Mission *m)
{
    if (!m) return;
    memset(m, 0, sizeof *m);
}

bool H24_Start(H24Mission *m, uint8_t task_id, uint8_t speed_cms,
               float yaw_deg, float dist_mm, bool imu_ready, uint32_t now_us)
{
    if (!m || m->state == H24_STATE_RUNNING || task_id < 1U || task_id > 4U ||
        speed_cms < H24_MIN_SPEED_CMS || speed_cms > H24_MAX_SPEED_CMS ||
        !imu_ready || !isfinite(yaw_deg) || !isfinite(dist_mm)) {
        return false;
    }
    memset(m, 0, sizeof *m);
    m->state = H24_STATE_RUNNING;
    m->task_id = task_id;
    m->speed_cms = speed_cms;
    m->laps_target = (task_id == 4U) ? 4U : 1U;
    m->yaw0_deg = yaw_deg;
    m->task_start_us = now_us;

    const float est_lap_mm = (task_id == 1U) ? 1800.0f : 7200.0f;
    const float speed_mms = (float)speed_cms * 10.0f;
    const float timeout_s = ((est_lap_mm * (float)m->laps_target) / speed_mms) * 2.5f + 10.0f;
    m->task_timeout_us = (uint32_t)(timeout_s * 1e6f);

    if (task_id == 1U || task_id == 2U) {
        enter_sub(m, H24_SUB_STRAIGHT, yaw_deg, dist_mm, now_us, 0.0f);
    } else {
        enter_sub(m, H24_SUB_ALIGN, yaw_deg - H24_DIAG_ANGLE_DEG, dist_mm, now_us, 0.0f);
    }
    return true;
}

void H24_Stop(H24Mission *m, H24FailReason reason)
{
    if (!m) return;
    if (m->state == H24_STATE_RUNNING) {
        m->state = (reason == H24_FAIL_STOPPED) ? H24_STATE_ABORTED : H24_STATE_FAILED;
        m->fail_reason = reason;
        m->sub_state = H24_SUB_IDLE;
    }
}

bool H24_IsRunning(const H24Mission *m)
{
    return m && m->state == H24_STATE_RUNNING;
}

void H24_Step(H24Mission *m, const H24Input *in, H24Output *out)
{
    if (!m || !in || !out) return;
    *out = (H24Output){0};
    const uint32_t now_ms = in->now_us / 1000U;
    out->indicator_on = (m->pulse_until_ms != 0U) && ((int32_t)(m->pulse_until_ms - now_ms) > 0);
    if (m->state != H24_STATE_RUNNING) {
        out->brake = true;
        return;
    }
    if (!in->imu_valid || !isfinite(in->yaw_deg) || !isfinite(in->gz_dps)) {
        if (++m->imu_fail_streak >= H24_IMU_FAIL_STREAK_LIMIT) {
            H24_Stop(m, H24_FAIL_IMU);
        }
        out->brake = true;
        return;
    }
    m->imu_fail_streak = 0U;
    if ((uint32_t)(in->now_us - m->task_start_us) >= m->task_timeout_us) {
        H24_Stop(m, H24_FAIL_TIMEOUT);
        out->brake = true;
        return;
    }

    const float base_rpm = cms_to_rpm((float)m->speed_cms);
    const float turn_sign = in->heading_invert ? 1.0f : -1.0f;
    const float dt_ms = (in->dt_s > 0.0f && isfinite(in->dt_s)) ? in->dt_s * 1000.0f : 10.0f;
    const float seg_dist = fabsf(in->dist_mm - m->seg_start_dist_mm);
    const float yaw_err = wrap_deg_180(m->target_yaw_deg - in->yaw_deg);
    out->active = true;
    out->curve_trim_preset_rpm = m->curve_trim_preset_rpm;

    if (m->sub_state == H24_SUB_STRAIGHT) {
        if (seg_dist >= H24_STRAIGHT_MM) {
            advance_leg(m, in->dist_mm, in->now_us, out);
            out->brake = (m->state != H24_STATE_RUNNING);
            return;
        }
        float speed_cms = (float)m->speed_cms;
        const float rem = H24_STRAIGHT_MM - seg_dist;
        if (rem < H24_STRAIGHT_DECEL_MM) {
            speed_cms = H24_STRAIGHT_CREEP_CMS +
                (speed_cms - H24_STRAIGHT_CREEP_CMS) * (rem / H24_STRAIGHT_DECEL_MM);
        }
        const float s_rpm = cms_to_rpm(speed_cms);
        const float steer = turn_sign * clampf(0.8f * yaw_err - 0.12f * in->gz_dps, -18.0f, 18.0f);
        out->target_rpm_a = s_rpm + steer;
        out->target_rpm_b = s_rpm - steer;
        return;
    }

    if (m->sub_state == H24_SUB_ALIGN) {
        const uint32_t align_ms = (uint32_t)(in->now_us - m->sub_start_us) / 1000U;
        if (fabsf(yaw_err) <= H24_ALIGN_TOL_DEG) {
            enter_sub(m, H24_SUB_DIAG, m->target_yaw_deg, in->dist_mm, in->now_us, 0.0f);
            return;
        }
        if (align_ms >= H24_ALIGN_TIMEOUT_MS) {
            H24_Stop(m, H24_FAIL_TIMEOUT);
            out->brake = true;
            return;
        }
        const float turn_rpm = turn_sign * clampf(1.4f * yaw_err - 0.14f * in->gz_dps, -40.0f, 40.0f);
        out->target_rpm_a = turn_rpm;
        out->target_rpm_b = -turn_rpm;
        return;
    }

    if (m->sub_state == H24_SUB_DIAG) {
        if (seg_dist >= H24_DIAG_BLIND_MM) {
            if (in->gray_active_count >= 1U) m->line_detect_ms += dt_ms;
            else m->line_detect_ms = 0.0f;
            if (m->line_detect_ms >= H24_LINE_DEBOUNCE_MS || seg_dist >= H24_DIAG_MAX_MM) {
                advance_leg(m, in->dist_mm, in->now_us, out);
                out->brake = (m->state != H24_STATE_RUNNING);
                return;
            }
        }
        const float steer = turn_sign * clampf(0.8f * yaw_err - 0.12f * in->gz_dps, -18.0f, 18.0f);
        out->target_rpm_a = base_rpm + steer;
        out->target_rpm_b = base_rpm - steer;
        return;
    }

    /* H24_SUB_ARC: 循迹半圆弧，绝对航向出弧（弧长 >= 1200 mm 且容差 ±5°）。 */
    const bool yaw_exit = seg_dist >= H24_ARC_EXIT_MIN_MM &&
                          fabsf(yaw_err) <= H24_ARC_EXIT_YAW_TOL_DEG;
    if (yaw_exit) {
        advance_leg(m, in->dist_mm, in->now_us, out);
        out->brake = (m->state != H24_STATE_RUNNING);
        return;
    }
    const float diff = (in->gray_active_count == 0U)
        ? m->curve_trim_preset_rpm
        : clampf(8.0f * in->gray_pos + m->curve_trim_preset_rpm, -0.45f * base_rpm, 0.45f * base_rpm);
    out->target_rpm_a = base_rpm + diff;
    out->target_rpm_b = base_rpm - diff;
}
