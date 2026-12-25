#ifdef H24_MISSION_HOST_TEST
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "h24_mission.h"

static void run_task_sim(uint8_t task_id, uint8_t expected_vertices)
{
    H24Mission m;
    H24_Init(&m);
    assert(!H24_Start(&m, task_id, 32U, 0.0f, 0.0f, false, 0U));
    assert(!H24_Start(&m, 5U, 32U, 0.0f, 0.0f, true, 0U));
    assert(!H24_Start(&m, task_id, 10U, 0.0f, 0.0f, true, 0U));
    assert(H24_Start(&m, task_id, 32U, 0.0f, 0.0f, true, 0U));

    float dist = 0.0f;
    float yaw = 0.0f;
    uint32_t now_us = 0U;
    unsigned pulses = 0U;
    for (unsigned tick = 0; tick < 20000U && H24_IsRunning(&m); ++tick) {
        now_us += 10000U;
        uint8_t gray = 1U;
        if (m.sub_state == H24_SUB_STRAIGHT) {
            /* 直道全程忽略黑线干扰。 */
            gray = (tick & 1U) ? 8U : 0U;
            yaw = m.target_yaw_deg;
            dist += 3.2f;
        } else if (m.sub_state == H24_SUB_ALIGN) {
            yaw = m.target_yaw_deg;
        } else if (m.sub_state == H24_SUB_DIAG) {
            yaw = m.target_yaw_deg;
            dist += 3.2f;
            /* 盲区内有干扰黑线应忽略，超过 1350 mm 后见线进入弧段。 */
            gray = (dist - m.seg_start_dist_mm < H24_DIAG_BLIND_MM) ? 4U : 2U;
        } else if (m.sub_state == H24_SUB_ARC) {
            dist += 3.2f;
            if (dist - m.seg_start_dist_mm >= H24_ARC_EXIT_MIN_MM) {
                yaw = m.target_yaw_deg;
            }
        }
        H24Input in = {
            .dist_mm = dist, .yaw_deg = yaw, .gz_dps = 0.0f,
            .imu_valid = true, .gray_active_count = gray, .gray_pos = 0.0f,
            .dt_s = 0.01f, .now_us = now_us, .heading_invert = false,
        };
        H24Output out;
        H24_Step(&m, &in, &out);
        if (out.vertex_pulse) ++pulses;
    }
    assert(m.state == H24_STATE_DONE);
    assert(m.vertex_count == expected_vertices);
    assert(pulses == expected_vertices);
}

int main(void)
{
    run_task_sim(1U, 1U);
    run_task_sim(2U, 4U);
    run_task_sim(3U, 4U);
    run_task_sim(4U, 16U);

    /* STOP 急停中止验证 */
    H24Mission m;
    H24_Init(&m);
    assert(H24_Start(&m, 2U, 32U, 0.0f, 0.0f, true, 0U));
    /* 重复启动拒绝 */
    assert(!H24_Start(&m, 2U, 32U, 0.0f, 0.0f, true, 0U));
    /* 单帧/两帧 IMU 失效不立刻判失败，连续 3 帧才判 FAILED */
    H24Input bad_imu = {.dist_mm = 0.0f, .yaw_deg = 0.0f, .gz_dps = 0.0f,
                        .imu_valid = false, .gray_active_count = 0U, .gray_pos = 0.0f,
                        .dt_s = 0.01f, .now_us = 10000U, .heading_invert = false};
    H24Output o;
    H24_Step(&m, &bad_imu, &o);
    assert(H24_IsRunning(&m) && o.brake);
    bad_imu.now_us = 20000U;
    H24_Step(&m, &bad_imu, &o);
    assert(H24_IsRunning(&m) && o.brake);
    bad_imu.now_us = 30000U;
    H24_Step(&m, &bad_imu, &o);
    assert(m.state == H24_STATE_FAILED && m.fail_reason == H24_FAIL_IMU);

    H24_Init(&m);
    assert(H24_Start(&m, 2U, 32U, 0.0f, 0.0f, true, 0U));
    H24_Stop(&m, H24_FAIL_STOPPED);
    assert(m.state == H24_STATE_ABORTED && !H24_IsRunning(&m));
    puts("H24 mission tests passed: task 1..4 geometry, vertex cues 1/4/4/16, IMU gate, STOP");
    return 0;
}
#endif
