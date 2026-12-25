/* UART1 PA8/PA9, 460800 8N1. TIMG12 supplies the IMU and motor timebase. */
#include "ti_msp_dl_config.h"
#include "hardware/IMU660RB/imu660rb_calibration_protocol.h"
#include "hardware/grayscale/grayscale.h"
#include "hardware/IMU660RB/imu660rb_uart_tx_queue.h"
#include "hardware/motor.h"
#include "hardware/motion.h"
#include "hardware/oled_ssd1306.h"
#include "hardware/board_keys.h"
#include "hardware/board_indicator.h"
#include "hardware/zdt_x42s.h"
#include "hardware/vision_uart.h"
#include "hardware/ball_balance.h"
#include "hardware/h24_mission.h"
#include "motor_test_protocol.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define RX_SIZE 512U
#define RX_ERROR_MASK (DL_UART_ERROR_OVERRUN | DL_UART_ERROR_BREAK | DL_UART_ERROR_PARITY | DL_UART_ERROR_FRAMING)
static volatile uint8_t rx[RX_SIZE];
static volatile unsigned rx_head, rx_tail;
static volatile bool rx_fault_pending;
static volatile uint32_t rx_hw_errors, rx_buffer_full;
static ImuTxQueue tx;
static Imu660rb imu;
static ImuCalProtocol protocol;
static MotorTestProtocol motor_protocol;
static MotorStore motor_store;
static bool motor_ready;
static uint32_t previous_ticks, time_us, remaining_ticks;
static uint32_t motor_sequence, motor_frames_queued;
static bool cal_chassis_stationary = true;
static uint8_t latest_gray_bits;
static uint32_t latest_gray_us;
static bool latest_gray_valid;
static OledState oled;
static BoardKeys board_keys;
static BoardIndicator board_indicator;
static ZdtX42s stepper_x42s;
static VisionUart vision_uart;
static BallBalance ball_balance;
static H24Mission h24_mission;
static uint32_t last_h24_step_us;

static int send_formatted(bool high, const char *line, size_t capacity, int length);

static const MotorSpeedConfig motor_speed_config = {
    .encoder = {ENCODER_DEFAULT_CPR, ENCODER_DEFAULT_CPR, ENCODER_SPEED_FILTER_DEFAULT_US},
    /* MG370 12V 1:34：800‰ 与 220 RPM（约 75 cm/s）匹配，保留压降余量并使弯道防饱和保护生效。 */
    .pid = {.kp = 0.8f, .ki = 4.5f, .duty_limit = 800U,
            .rpm_limit = 220.0f},
    /* 台架起始值，正反转最小有效占空比分别实测后设定。 */
    .deadzone = {.a_forward = 50, .a_reverse = 50, .b_forward = 50, .b_reverse = 50},
    .host_timeout_us = MOTOR_SPEED_DEFAULT_TIMEOUT_US,
};

static bool motion_imu_ready(uint32_t now)
{
    return imu.ready && imu.calibrated && imu.attitude_valid && imu.euler_cache_valid &&
           imu.calibration_state != IMU_CAL_SAMPLING &&
           now - imu.euler_cache_us <= MOTOR_HEADING_MAX_AGE_US &&
           isfinite(imu.yaw_continuous_deg) && isfinite(imu.gyro_dps[2]);
}

static long scaled_motion(float value, float scale)
{
    const float scaled = value * scale;
    return (long)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
}

static void motion_telemetry_service(uint32_t now, char *line, uint16_t capacity)
{
    static MotionTaskInfo reported_task;
    static uint32_t last_task_us, last_odom_us, reported_odom_revision;
    static MotionTaskState reported_track_state;
    static uint32_t reported_track_junctions, last_track_us;
    static LineTrackSegment reported_track_segment;
    static bool have_track_report;
    static MotionSeqInfo reported_sequence;
    static uint32_t last_sequence_us;
    static bool have_sequence_report;
    MotionTaskInfo task;
    MotionOdometry odometry;
    if (Motion_ReadTask(&task) && Motion_ReadOdometry(&odometry)) {
        const bool transitioned = task.mode != reported_task.mode || task.state != reported_task.state ||
                                  task.reason != reported_task.reason;
        if (transitioned || (Motion_IsRunning() && now - last_task_us >= 100000U)) {
            if (transitioned || tx.low_count < IMU_TX_LOW_SLOTS) {
                const int n = snprintf(line, capacity, "MMOT,1,%u,%u,%u,%ld,%ld,%ld\n",
                    (unsigned)task.mode, (unsigned)task.state, (unsigned)task.reason,
                    (long)task.target, (long)task.progress, (long)task.error);
                if (send_formatted(transitioned, line, capacity, n) == 0) {
                    reported_task = task;
                    last_task_us = now;
                }
            }
        }
        const bool odom_reset = odometry.revision != reported_odom_revision;
        const uint32_t odom_period_us = Motion_IsRunning() ? 100000U : 200000U;
        const bool odom_periodic = (uint32_t)(now - last_odom_us) >= odom_period_us;
        if ((odom_reset || odom_periodic) && tx.low_count < IMU_TX_LOW_SLOTS) {
            const int n = snprintf(line, capacity, "MODOM,1,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%u\n",
                (unsigned long)odometry.time_us,
                scaled_motion(odometry.x_mm, 1.0f), scaled_motion(odometry.y_mm, 1.0f),
                scaled_motion(odometry.dist_mm, 1.0f), scaled_motion(odometry.dist_a_mm, 1.0f),
                scaled_motion(odometry.dist_b_mm, 1.0f), scaled_motion(odometry.yaw_deg, 100.0f),
                odometry.heading_valid ? 1U : 0U);
            if (send_formatted(false, line, capacity, n) == 0) {
                reported_odom_revision = odometry.revision;
                last_odom_us = now;
            }
        }

        MotionTrackInfo track;
        if (Motion_ReadTrack(&track)) {
            const bool is_track = task.mode == MOTION_MODE_TRACK;
            const bool track_state_changed = is_track &&
                (!have_track_report || task.state != reported_track_state);
            const bool junction_changed = is_track &&
                track.junction_count != reported_track_junctions;
            const bool segment_changed = is_track &&
                track.segment != reported_track_segment;
            const bool terminal = is_track && task.state != MOTION_STATE_RUNNING &&
                (!have_track_report || reported_track_state == MOTION_STATE_RUNNING);
            const bool periodic = is_track && task.state == MOTION_STATE_RUNNING &&
                now - last_track_us >= 100000U;
            if (track_state_changed || junction_changed || segment_changed || terminal || periodic) {
                if (tx.low_count < IMU_TX_LOW_SLOTS) {
                    const int n = snprintf(line, capacity, "MTRK,1,%u,%u,%ld,%ld,%lu,%lu,%u\n",
                        (unsigned)track.active_mask, (unsigned)track.active_count,
                        scaled_motion(track.position, 100.0f),
                        scaled_motion(track.diff_rpm, 100.0f),
                        (unsigned long)track.lost_ms, (unsigned long)track.junction_count,
                        (unsigned)track.segment);
                    if (send_formatted(false, line, capacity, n) == 0) {
                        reported_track_state = task.state;
                        reported_track_junctions = track.junction_count;
                        reported_track_segment = track.segment;
                        last_track_us = now;
                        have_track_report = true;
                    }
                }
            }
        }

        MotionSeqInfo sequence;
        if (Motion_ReadSeq(&sequence)) {
            const bool changed = !have_sequence_report ||
                sequence.state != reported_sequence.state ||
                sequence.reason != reported_sequence.reason ||
                sequence.current_step != reported_sequence.current_step ||
                sequence.total_steps != reported_sequence.total_steps ||
                sequence.step_mode != reported_sequence.step_mode;
            const bool periodic = sequence.state == MOTION_SEQ_RUNNING &&
                now - last_sequence_us >= 100000U;
            if (changed || periodic) {
                const int n = snprintf(line, capacity, "MSEQ,1,%u,%u,%u,%u,%u\n",
                    (unsigned)sequence.state, (unsigned)sequence.reason,
                    (unsigned)sequence.current_step, (unsigned)sequence.total_steps,
                    (unsigned)sequence.step_mode);
                if (send_formatted(changed, line, capacity, n) == 0) {
                    reported_sequence = sequence;
                    last_sequence_us = now;
                    have_sequence_report = true;
                }
            }
        }
    }
}

static void load_motor_config(MotorSpeedConfig *speed, EncoderConfig *encoder)
{
    MotorStore_Init(&motor_store, MotorStore_Mspm0Port());
    *speed = motor_speed_config;
    *encoder = Encoder_BoardConfig;
    /* 无有效记录（含 v1 平滑迁移后的默认值）时回到当前固件默认值。 */
    (void)Motor_SpeedSetFeedforward(MOTOR_STORE_KV_DEFAULT_M, MOTOR_STORE_KV_DEFAULT_M);
    if (motor_store.slot < 0) return;
    const MotorStoreValues *v = &motor_store.saved;
    speed->pid = (MotorSpeedPidConfig){
        .kp = (float)v->kp_m / 1000.0f, .ki = (float)v->ki_m / 1000.0f,
        .kd = (float)v->kd_m / 1000.0f, .duty_limit = v->duty_limit,
        .rpm_limit = (float)v->rpm_limit_crpm / 100.0f,
    };
    speed->deadzone = (MotorDeadzone){v->a_forward, v->a_reverse, v->b_forward, v->b_reverse};
    speed->encoder.counts_per_rev_1 = (float)v->cpr_a;
    speed->encoder.counts_per_rev_2 = (float)v->cpr_b;
    encoder->invert_1 = (v->invert_mask & 1U) != 0U;
    encoder->invert_2 = (v->invert_mask & 2U) != 0U;
    speed->heading_invert = (v->invert_mask & 4U) != 0U;
    (void)Motor_SpeedSetFeedforward(v->kv_a_m, v->kv_b_m);
}

static void clock_init(void)
{
    DL_TimerG_reset(TIMG12);
    DL_TimerG_enablePower(TIMG12);
    delay_cycles(16);
    const DL_TimerG_ClockConfig clk = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1, .prescale = 0
    };
    const DL_TimerG_TimerConfig cfg = {
        .timerMode = DL_TIMER_TIMER_MODE_PERIODIC, .period = UINT32_MAX,
        .startTimer = DL_TIMER_START,
        .genIntermInt = DL_TIMER_INTERM_INT_DISABLED, .counterVal = 0
    };
    DL_TimerG_setClockConfig(TIMG12, &clk);
    DL_TimerG_initTimerMode(TIMG12, &cfg);
    DL_TimerG_enableClock(TIMG12);
    previous_ticks = DL_TimerG_getTimerCount(TIMG12);
}
/* TIMG12 runs from MCLK (80MHz in this project). Carry fractional ticks;
 * unlike an interrupt tick, elapsed time includes Flash interrupt masking. */
static uint32_t micros(void)
{
    uint32_t current = DL_TimerG_getTimerCount(TIMG12);
    uint32_t ticks = previous_ticks - current;
    previous_ticks = current;
    time_us += ticks / (CPUCLK_FREQ / 1000000U);
    remaining_ticks += ticks % (CPUCLK_FREQ / 1000000U);
    time_us += remaining_ticks / (CPUCLK_FREQ / 1000000U);
    remaining_ticks %= CPUCLK_FREQ / 1000000U;
    return time_us;
}
static uint32_t zdt_now_us(void *ctx)
{
    (void)ctx;
    return micros();
}

static void delay_ms(uint32_t ms)
{
    while (ms--) delay_cycles(CPUCLK_FREQ / 1000U);
}
static int tx_enqueue_irqsafe(bool high, const char *line, size_t length)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    int rc = imu_tx_enqueue(&tx, high, line, length);
    if (rc == 0) {
        while (!DL_UART_Main_isTXFIFOFull(UART_1_INST)) {
            uint8_t c;
            if (!imu_tx_pop(&tx, &c)) break;
            DL_UART_Main_transmitData(UART_1_INST, c);
        }
        if (tx.active != 0U || tx.high_count != 0U || tx.low_count != 0U) {
            DL_UART_Main_enableInterrupt(UART_1_INST, DL_UART_MAIN_INTERRUPT_TX);
        }
    }
    __set_PRIMASK(primask);
    return rc;
}

static void tx_note_low_drop_irqsafe(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ++tx.low_dropped;
    __set_PRIMASK(primask);
}

static int send_line(void *ctx, const char *line, size_t length)
{
    (void)ctx;
    return tx_enqueue_irqsafe(true, line, length);
}

static int send_formatted(bool high, const char *line, size_t capacity, int length)
{
    if (length <= 0 || (size_t)length >= capacity) return 1;
    return tx_enqueue_irqsafe(high, line, (size_t)length);
}

static void motor_telemetry_service(uint32_t now, char *line, uint16_t capacity)
{
    /* 遥测由主循环快照生成；队列优先级仅影响输出顺序，不改变状态源。 */
    static MotorHeadingMode reported_heading;
    static uint32_t last_heading_us;
    static MotorDeadzoneProbeInfo reported_probe;
    static uint32_t last_probe_us;
    static MotorStepIdInfo reported_step_id;
    static uint32_t last_step_id_us;
    static MotorTurnProbeInfo reported_turn_probe;
    static uint32_t last_turn_probe_us;
    static uint32_t last_mpid_time_us;
    static bool have_mpid_time;
    static uint32_t last_mpid_report_us;
    static bool reported_running;
    static bool have_mpid_report;
    MotorSpeedSample sample;
    const bool imu_valid = motion_imu_ready(now);
    if (!Motor_SpeedUpdate(now, &sample)) {
        Motion_Check(now, imu.yaw_continuous_deg, imu.attitude_losses, imu_valid);
        motion_telemetry_service(now, line, capacity);
        return;
    }
    const bool gray_valid = latest_gray_valid && (uint32_t)(now - latest_gray_us) <= 35000U;
    Motion_OnSample(&sample, imu.yaw_continuous_deg, imu.gyro_dps[2],
                    imu.attitude_losses, imu_valid, latest_gray_bits, gray_valid);
    motion_telemetry_service(now, line, capacity);
    MotorDeadzoneProbeInfo probe;
    const bool have_probe = Motor_DeadzoneProbeRead(&probe);
    MotorStepIdInfo step_id;
    const bool have_step_id = Motor_StepIdRead(&step_id);
    MotorTurnProbeInfo turn_probe;
    const bool have_turn_probe = Motor_HeadingDirProbeRead(&turn_probe);
    const bool probe_state_changed = have_probe &&
        (probe.state != reported_probe.state || probe.stage != reported_probe.stage ||
         probe.fail_reason != reported_probe.fail_reason ||
         probe.flipped_mask != reported_probe.flipped_mask);
    const bool step_state_changed = have_step_id && step_id.state != reported_step_id.state;
    const bool turn_state_changed = have_turn_probe && turn_probe.state != reported_turn_probe.state;
    const bool stationary = !sample.running && sample.fault == MOTOR_SPEED_FAULT_NONE &&
        sample.encoder_status == ENCODER_SPEED_READY && sample.duty_a == 0 && sample.duty_b == 0 &&
        sample.speed.delta_1 == 0 && sample.speed.delta_2 == 0;
    cal_chassis_stationary = !sample.running && sample.duty_a == 0 && sample.duty_b == 0 &&
        (sample.encoder_status != ENCODER_SPEED_READY ||
         (sample.speed.delta_1 == 0 && sample.speed.delta_2 == 0));
    imu660rb_set_stationary_hint(&imu, sample.speed.time_us, stationary);
    const bool duplicate_time_transition = have_mpid_time &&
        sample.speed.time_us == last_mpid_time_us &&
        (probe_state_changed || step_state_changed || turn_state_changed);
    const bool run_state_changed = !have_mpid_report || sample.running != reported_running;
    const bool immediate_mpid = probe_state_changed || step_state_changed ||
                                turn_state_changed || run_state_changed;
    const bool motor_active = sample.running || sample.duty_a != 0 || sample.duty_b != 0;
    const uint32_t mpid_period_us = motor_active ? 20000U : 50000U;
    const bool periodic_mpid = have_mpid_report &&
        (uint32_t)(now - last_mpid_report_us) >= mpid_period_us;
    uint16_t length;
    if (!duplicate_time_transition && (immediate_mpid || periodic_mpid)) {
        length = Motor_SpeedFormatTelemetry(&sample, motor_sequence++, line, capacity);
        if (length != 0U && tx_enqueue_irqsafe(false, line, length) == 0) {
            ++motor_frames_queued;
            last_mpid_time_us = sample.speed.time_us;
            have_mpid_time = true;
            last_mpid_report_us = now;
            reported_running = sample.running;
            have_mpid_report = true;
        }
    }
    const bool heading_lost_transition = sample.heading_mode == MOTOR_HEADING_LOST &&
                                         sample.heading_mode != reported_heading;
    if (sample.heading_mode != reported_heading ||
        (sample.heading_mode == MOTOR_HEADING_HOLD && now - last_heading_us >= 50000U)) {
        int n = snprintf(line, capacity, "MHD,1,%lu,%lu,%lu,%u,%ld,%ld\n",
                         (unsigned long)(motor_sequence - 1U), (unsigned long)sample.speed.time_us,
                         (unsigned long)sample.heading_sample_us, (unsigned)sample.heading_mode,
                         (long)(sample.heading_error_deg * 100.0f +
                                (sample.heading_error_deg < 0.0f ? -0.5f : 0.5f)),
                         (long)(sample.heading_trim_rpm * 100.0f +
                                (sample.heading_trim_rpm < 0.0f ? -0.5f : 0.5f)));
        if (send_formatted(heading_lost_transition, line, capacity, n) == 0) {
            reported_heading = sample.heading_mode;
            last_heading_us = now;
        }
    }

    if (have_probe) {
        bool result_changed = false;
        for (unsigned i = 0; i < 4U; ++i) {
            if (probe.deadzone[i] != reported_probe.deadzone[i] ||
                probe.breakaway[i] != reported_probe.breakaway[i] ||
                probe.recommended[i] != reported_probe.recommended[i]) {
                result_changed = true;
            }
        }
        const bool state_changed = probe.state != reported_probe.state ||
                                   probe.stage != reported_probe.stage ||
                                   probe.fail_reason != reported_probe.fail_reason ||
                                   probe.flipped_mask != reported_probe.flipped_mask;
        if (state_changed || result_changed ||
            (probe.state == MOTOR_DZ_PROBE_RUNNING && now - last_probe_us >= 100000U)) {
            int n = snprintf(line, capacity,
                "MDZ,1,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                (unsigned)probe.state, (unsigned)probe.stage, (unsigned)probe.fail_reason,
                (unsigned)probe.deadzone[0], (unsigned)probe.deadzone[1],
                (unsigned)probe.deadzone[2], (unsigned)probe.deadzone[3],
                (unsigned)probe.breakaway[0], (unsigned)probe.breakaway[1],
                (unsigned)probe.breakaway[2], (unsigned)probe.breakaway[3],
                (unsigned)probe.flipped_mask);
            const bool terminal_transition = state_changed &&
                (probe.state == MOTOR_DZ_PROBE_DONE || probe.state == MOTOR_DZ_PROBE_FAILED ||
                 probe.state == MOTOR_DZ_PROBE_ABORTED);
            if (send_formatted(terminal_transition, line, capacity, n) == 0) {
                reported_probe = probe;
                last_probe_us = now;
            }
        }
    }

    if (have_step_id) {
        const bool changed = step_id.state != reported_step_id.state ||
            step_id.phase != reported_step_id.phase ||
            step_id.fail_reason != reported_step_id.fail_reason ||
            step_id.low_a != reported_step_id.low_a || step_id.high_a != reported_step_id.high_a ||
            step_id.low_b != reported_step_id.low_b || step_id.high_b != reported_step_id.high_b ||
            step_id.step_t_us != reported_step_id.step_t_us;
        if (changed || (step_id.state == MOTOR_STEP_ID_RUNNING && now - last_step_id_us >= 100000U)) {
            int n = snprintf(line, capacity,
                "MSID,1,%u,%u,%u,%u,%u,%u,%u,%lu\n",
                (unsigned)step_id.state, (unsigned)step_id.phase, (unsigned)step_id.fail_reason,
                (unsigned)step_id.low_a, (unsigned)step_id.high_a,
                (unsigned)step_id.low_b, (unsigned)step_id.high_b,
                (unsigned long)step_id.step_t_us);
            const bool terminal_transition = step_id.state != reported_step_id.state &&
                (step_id.state == MOTOR_STEP_ID_DONE || step_id.state == MOTOR_STEP_ID_FAILED ||
                 step_id.state == MOTOR_STEP_ID_ABORTED);
            if (send_formatted(terminal_transition, line, capacity, n) == 0) {
                reported_step_id = step_id;
                last_step_id_us = now;
            }
        }
    }

    if (have_turn_probe) {
        const bool changed = turn_probe.state != reported_turn_probe.state ||
            turn_probe.fail_reason != reported_turn_probe.fail_reason ||
            turn_probe.heading_invert != reported_turn_probe.heading_invert;
        if (turn_state_changed || changed ||
            (turn_probe.state == MOTOR_TURN_PROBE_RUNNING && now - last_turn_probe_us >= 100000U)) {
            int n = snprintf(line, capacity, "MHT,1,%u,%u,%u,%ld\n",
                (unsigned)turn_probe.state, (unsigned)turn_probe.fail_reason,
                turn_probe.heading_invert ? 1U : 0U, (long)turn_probe.delta_yaw_cdeg);
            const bool terminal_transition = turn_state_changed &&
                (turn_probe.state == MOTOR_TURN_PROBE_DONE ||
                 turn_probe.state == MOTOR_TURN_PROBE_FAILED ||
                 turn_probe.state == MOTOR_TURN_PROBE_ABORTED);
            if (send_formatted(terminal_transition, line, capacity, n) == 0) {
                reported_turn_probe = turn_probe;
                last_turn_probe_us = now;
            }
        }
    }
}

static void h24_handle_line(const char *cmd, uint32_t now)
{
    int task = 0, speed = (int)H24_DEFAULT_SPEED_CMS;
    char tail = '\0';
    int matched = sscanf(cmd, "H24,%d,%d%c", &task, &speed, &tail);
    if (matched == 1) {
        char check[32];
        int n0 = snprintf(check, sizeof check, "H24,%d", task);
        if (n0 <= 0 || strcmp(cmd, check) != 0) {
            (void)send_line(NULL, "H24,ERR,FORMAT\n", 15U);
            return;
        }
    } else if (matched == 2) {
        char check[32];
        int n0 = snprintf(check, sizeof check, "H24,%d,%d", task, speed);
        if (n0 <= 0 || strcmp(cmd, check) != 0) {
            (void)send_line(NULL, "H24,ERR,FORMAT\n", 15U);
            return;
        }
    } else {
        (void)send_line(NULL, "H24,ERR,FORMAT\n", 15U);
        return;
    }
    if (task < 1 || task > 4 || speed < (int)H24_MIN_SPEED_CMS || speed > (int)H24_MAX_SPEED_CMS) {
        (void)send_line(NULL, "H24,ERR,RANGE\n", 14U);
        return;
    }
    MotorSpeedState sstate = {0};
    MotionOdometry odom = {0};
    (void)Motion_ReadOdometry(&odom);
    if (H24_IsRunning(&h24_mission) || Motion_IsRunning() ||
        !Motor_SpeedReadState(now, &sstate) || sstate.running || !motion_imu_ready(now)) {
        (void)send_line(NULL, "H24,ERR,NOT_READY\n", 18U);
        return;
    }
    Motor_SpeedSetHeadingHoldEnabled(false);
    if (!Motor_SpeedSetTargets(0.0f, 0.0f) || !Motor_SpeedStart(now)) {
        (void)send_line(NULL, "H24,ERR,START\n", 14U);
        return;
    }
    if (!H24_Start(&h24_mission, (uint8_t)task, (uint8_t)speed,
                   imu.yaw_continuous_deg, odom.dist_mm, true, now)) {
        Motor_SpeedStop();
        (void)send_line(NULL, "H24,ERR,RANGE\n", 14U);
        return;
    }
    last_h24_step_us = now;
    char reply[32];
    int n = snprintf(reply, sizeof reply, "H24,OK,%d,%d\n", task, speed);
    if (n > 0 && (size_t)n < sizeof reply) (void)send_line(NULL, reply, (size_t)n);
}

static void uart_service(void)
{
    /* TX is drained by UART_1_INST_IRQHandler; foreground handles RX recovery and commands. */
    /* A loss invalidates the accumulated command. Discard through the next LF;
     * never execute a suffix accidentally joined onto an earlier command. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool fault = rx_fault_pending;
    if (fault) {
        rx_tail = rx_head;
        rx_fault_pending = false;
        protocol.rx_length = 0;
        protocol.rx_overflow = false;
    }
    __set_PRIMASK(primask);
    static bool discard_line;
    static bool line_start = true;
    static bool motor_line;
    static bool h24_line;
    static char h24_buf[32];
    static unsigned h24_len;
    if (fault) {
        MotorTest_ResetInput(&motor_protocol);
        H24_Stop(&h24_mission, H24_FAIL_STOPPED);
        Motor_SpeedLinkLost();
        if (motor_ready) {
            cal_chassis_stationary = false;
            imu660rb_set_stationary_hint(&imu, micros(), false);
        }
        discard_line = true;
        line_start = true;
    }
    for (unsigned n = 0; n < 64U && rx_tail != rx_head; ++n) {
        uint8_t c = rx[rx_tail];
        rx_tail = (rx_tail + 1U) % RX_SIZE;
        /* Recheck after each byte; an ISR may detect a loss during draining. */
        if (rx_fault_pending) break;
        if (discard_line) {
            if (c == '\n') discard_line = false;
            continue;
        }
        if (line_start) {
            motor_line = c == 'M';
            h24_line = c == 'H';
            if (h24_line) h24_len = 0U;
        }
        line_start = c == '\n';
        uint32_t now = micros();
        if (h24_line) {
            if (c == '\n') {
                h24_buf[h24_len] = '\0';
                h24_handle_line(h24_buf, now);
                h24_line = false;
            } else if (c != '\r' && h24_len < sizeof h24_buf - 1U) {
                h24_buf[h24_len++] = (char)c;
            }
        } else if (motor_line) {
            /* 一次接收可能跨越 Flash 操作，在命令真正执行时检查姿态时效。 */
            if (line_start) {
                MotorTest_SetImuState(&motor_protocol, imu.yaw_continuous_deg, imu.gyro_dps[2],
                                      imu.attitude_losses, motion_imu_ready(now));
            }
            MotorTest_Receive(&motor_protocol, c, now,
                              protocol.active || imu.calibration_state == IMU_CAL_SAMPLING,
                              tx.high_count < IMU_TX_HIGH_SLOTS);
            if (line_start) {
                MotorSpeedState state;
                if (motor_ready && (!Motor_SpeedReadState(now, &state) || state.running)) {
                    cal_chassis_stationary = false;
                    imu660rb_set_stationary_hint(&imu, now, false);
                }
            }
        } else {
            if (line_start) {
                MotorSpeedState state;
                protocol.motor_running = (Motor_SpeedReadState(now, &state) && state.running) ||
                                         Motion_IsRunning();
            }
            imu_cal_protocol_receive(&protocol, &c, 1, now);
        }
    }
}
void UART_1_INST_IRQHandler(void)
{
    /* Keep ISR bounded; parsing and Flash operations stay in the foreground. */
    for (unsigned n = 0; n < 16U && !DL_UART_Main_isRXFIFOEmpty(UART_1_INST); ++n) {
        uint32_t data = UART_1_INST->RXDATA; /* Read data/error flags once. */
        if (data & RX_ERROR_MASK) {
            ++rx_hw_errors;
            rx_fault_pending = true;
        }
        if (rx_fault_pending) continue;
        unsigned next = (rx_head + 1U) % RX_SIZE;
        if (next == rx_tail) {
            ++rx_buffer_full;
            rx_fault_pending = true;
            continue;
        }
        rx[rx_head] = (uint8_t)data;
        rx_head = next;
    }
    for (unsigned n = 0; n < 8U && !DL_UART_Main_isTXFIFOFull(UART_1_INST); ++n) {
        uint8_t c;
        if (!imu_tx_pop(&tx, &c)) {
            DL_UART_Main_disableInterrupt(UART_1_INST, DL_UART_MAIN_INTERRUPT_TX);
            break;
        }
        DL_UART_Main_transmitData(UART_1_INST, c);
    }
    DL_UART_Main_clearInterruptStatus(UART_1_INST,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR |
        DL_UART_MAIN_INTERRUPT_TX);
    /* A byte may arrive during the clear, or remain after the bounded drain. */
    if (!DL_UART_Main_isRXFIFOEmpty(UART_1_INST))
        NVIC_SetPendingIRQ(UART_1_INST_INT_IRQN);
}
static void uart_rx_init(void)
{
    DL_UART_Main_disable(UART_1_INST);
    DL_UART_Main_enableFIFOs(UART_1_INST);
    DL_UART_Main_setRXFIFOThreshold(UART_1_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART_1_INST, DL_UART_TX_FIFO_LEVEL_3_4_EMPTY);
    while (!DL_UART_Main_isRXFIFOEmpty(UART_1_INST)) (void)DL_UART_Main_receiveData(UART_1_INST);
    DL_UART_Main_clearInterruptStatus(UART_1_INST,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR |
        DL_UART_MAIN_INTERRUPT_TX);
    DL_UART_Main_disableInterrupt(UART_1_INST, DL_UART_MAIN_INTERRUPT_TX);
    DL_UART_Main_enableInterrupt(UART_1_INST,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR);
    NVIC_ClearPendingIRQ(UART_1_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_1_INST_INT_IRQN);
    DL_UART_Main_enable(UART_1_INST);
}

int main(void)
{
    static char line[192];
    uint32_t sequence = 0, gray_sequence = 0;
    uint32_t last_imu = 0, last_gray_scan = 0, last_gray_report = 0;
    uint32_t last_ui_tick = 0, last_oled_render = 0;
    uint32_t last_stats = 0, last_motor_stats = 0, last_mbal = 0;
    uint32_t last_bb_step_us = 0U;
    uint32_t prev_vis_frames = 0U, prev_vis_us = 0U;
    bool have_vis_prev = false, have_bb_step = false;
    uint8_t reported_gray_bits = 0U;
    bool have_gray_report = false;
    bool run_timer_active = false;
    bool last_run_was_seq = false, prev_is_running = false;
    uint8_t prev_ind_state = 0U;
    uint32_t run_start_us = 0U, run_elapsed_ms = 0U;
    uint32_t reported_high = 0, reported_low = 0;
    uint32_t reported_hw_errors = 0, reported_rx_full = 0;
    SYSCFG_DL_init();
    clock_init();
    /* Hold STBY low before probing Flash. Only configuration is restored. */
    motor_ready = Motor_Init(&Motor_BoardConfig);
    MotorSpeedConfig boot_speed;
    EncoderConfig boot_encoder;
    load_motor_config(&boot_speed, &boot_encoder);
    motor_ready = motor_ready && Encoder_Init(&boot_encoder);
    ImuPort port = imu660rb_mspm0_port(delay_ms);
    int init_result = imu660rb_init(&imu, &port);
    imu_cal_protocol_init(&protocol, &imu, send_line, NULL);
    imu_cal_protocol_set_init_result(&protocol, init_result);
    MotorTest_Init(&motor_protocol, send_line, NULL, boot_encoder.invert_1, boot_encoder.invert_2, &motor_store);
    uart_rx_init();
    motor_ready = motor_ready && Motor_SpeedInit(&boot_speed, micros());
    Motion_Init();
    H24_Init(&h24_mission);
    {
        uint32_t boot_now = micros();
        OledPort oled_port = Oled_Mspm0Port();
        Oled_Init(&oled, &oled_port, boot_now);
        BoardKeysPort keys_port = BoardKeys_Mspm0Port();
        BoardKeys_Init(&board_keys, &keys_port, boot_now / 1000U);
        BoardIndicatorPort ind_port = BoardIndicator_Mspm0Port();
        BoardIndicator_Init(&board_indicator, &ind_port, boot_now / 1000U);
        BoardIndicator_SetLed(&board_indicator, IND_LED_BLINK_SLOW, boot_now / 1000U);
        ZdtX42sPort zdt_port = ZdtX42s_Mspm0Port();
        zdt_port.now_us = zdt_now_us;
        ZdtX42s_Init(&stepper_x42s, &zdt_port, NULL);
        BallBalance_Init(&ball_balance, NULL);
        MotorTest_SetBallContext(&motor_protocol, &ball_balance, &stepper_x42s);
        Vision_Init(&vision_uart, VISION_DEFAULT_TIMEOUT_US);
        Vision_Mspm0Init();
    }
    /* 中断优先级分层：编码器 GPIO 最高(0)，UART 通信次之(2)。 */
    NVIC_SetPriority(GPIOA_INT_IRQn, 0U);
    NVIC_SetPriority(UART_1_INST_INT_IRQN, 2U);
    NVIC_SetPriority(UART2_INT_IRQn, 2U);
    NVIC_SetPriority(UART3_INT_IRQn, 2U);
    int length = snprintf(line, sizeof line, "BOOT IMU_CAL_V1 init=%d code=%u\nIERR,1,0,%u,%d\n", init_result,
        (unsigned)imu_cal_error_from_result(init_result), (unsigned)imu_cal_error_from_result(init_result), init_result);
    (void)send_formatted(true, line, sizeof line, length);
    length = snprintf(line, sizeof line, "LOG MPID_V1 init=%u counts_per_rev_a=%u counts_per_rev_b=%u scale=UNVERIFIED\n",
                      motor_ready ? 1U : 0U, (unsigned)boot_speed.encoder.counts_per_rev_1,
                      (unsigned)boot_speed.encoder.counts_per_rev_2);
    (void)send_formatted(true, line, sizeof line, length);
    for (;;) {
        uint32_t now = micros();
        /* Operator must keep the module stationary after requesting START.
         * No claim of an independently measured vehicle stop state is made. */
        if (imu.ready)
            imu_cal_protocol_note_sample(&protocol, imu660rb_poll(&imu, now, cal_chassis_stationary));
        imu_cal_protocol_update(&protocol, micros());
        if (motor_ready) {
            imu660rb_update_euler(&imu);
            Motor_SpeedSetHeading(imu.yaw_continuous_deg, imu.gyro_dps[2], imu.euler_cache_us,
                                  imu.attitude_losses, motion_imu_ready(micros()));
        }
        /* 200 Hz (5 ms) grayscale scan runs before control so Motion_OnSample sees fresh frames. */
        uint32_t gray_now = micros();
        if ((uint32_t)(gray_now - last_gray_scan) >= 5000U) {
            last_gray_scan += ((uint32_t)(gray_now - last_gray_scan) / 5000U) * 5000U;
            (void)grayscale_start();
        }
        uint8_t gray;
        if (grayscale_poll(gray_now, &gray)) {
            latest_gray_bits = gray;
            latest_gray_us = gray_now;
            latest_gray_valid = true;
        }
        Motion_SetGrayInput(latest_gray_bits, latest_gray_us, latest_gray_valid);
        uart_service();
        now = micros();
        Vision_Mspm0Poll(&vision_uart, now);
        ZdtX42s_Mspm0Poll(&stepper_x42s, now);
        if ((uint32_t)(now - last_ui_tick) >= 20000U) {
            const uint32_t ui_elapsed_us = (uint32_t)(now - last_ui_tick);
            last_ui_tick += (ui_elapsed_us / 20000U) * 20000U;
            uint32_t now_ms = now / 1000U;
            BoardKeys_Update(&board_keys, now_ms);
            BoardKeyEvent key_evt;
            while (BoardKeys_PopEvent(&board_keys, &key_evt)) {
                /* KEY1..KEY6 strictly reserved for future competition task binding. */
                (void)key_evt;
            }
            BoardIndicator_Update(&board_indicator, now_ms);
        }
        if (ball_balance.enabled) {
            VisionBallState vis_ball;
            Vision_GetBallState(&vision_uart, now, &vis_ball);
            const bool vis_new = vis_ball.valid && (!have_vis_prev || vis_ball.frame_count != prev_vis_frames);
            const uint32_t bb_elapsed_us = have_bb_step ? (uint32_t)(now - last_bb_step_us) : 10000U;
            /* Event-driven on fresh vision frame (>=5 ms floor) with 100 Hz (10 ms) fallback. */
            if ((vis_new && bb_elapsed_us >= 5000U) || bb_elapsed_us >= 10000U) {
                last_bb_step_us = now;
                have_bb_step = true;
                float bb_dt_s = (float)bb_elapsed_us * 1e-6f;
                if (bb_dt_s < 0.005f) bb_dt_s = 0.005f;
                else if (bb_dt_s > 0.10f) bb_dt_s = 0.10f;
                float vis_dt_s = bb_dt_s;
                if (vis_new && have_vis_prev) {
                    uint32_t du = (uint32_t)(vis_ball.last_frame_us - prev_vis_us);
                    if (du >= 5000U && du <= 200000U) vis_dt_s = (float)du * 1e-6f;
                }
                if (vis_new) {
                    prev_vis_frames = vis_ball.frame_count;
                    prev_vis_us = vis_ball.last_frame_us;
                    have_vis_prev = true;
                } else if (!vis_ball.valid) {
                    have_vis_prev = false;
                }
                const bool bb_imu_ok = motion_imu_ready(now);
                float accel_x_mps2 = 0.0f;
                if (bb_imu_ok) {
                    const float gx_unit = 2.0f * (imu.q[1] * imu.q[3] - imu.q[0] * imu.q[2]);
                    accel_x_mps2 = (imu.accel_g[0] - gx_unit) * BALL_BALANCE_GRAVITY_MPS2;
                }
                const BallBalanceInput bb_in = {
                    .pos_mm = (float)vis_ball.ball_pos_01mm * 0.1f,
                    .vis_valid = vis_ball.valid,
                    .vis_is_new_frame = vis_new,
                    .vis_dt_s = vis_dt_s,
                    .speed_cms = Motion_GetLinearSpeedCms(),
                    .gyro_z_dps = imu.gyro_dps[2],
                    .pitch_deg = imu.pitch_deg,
                    .roll_deg = imu.roll_deg,
                    .imu_valid = bb_imu_ok,
                    .dt_s = bb_dt_s,
                    .accel_x_mps2 = accel_x_mps2,
                    .has_linear_accel = bb_imu_ok,
                };
                int32_t cmd_cdeg = BallBalance_Step(&ball_balance, &bb_in);
                (void)ZdtX42s_PosMoveCdegIfChanged(&stepper_x42s, cmd_cdeg);
            }
        } else {
            have_vis_prev = false;
            have_bb_step = false;
        }
        if ((uint32_t)(now - last_mbal) >= 50000U && tx.low_count < IMU_TX_LOW_SLOTS) {
            VisionBallState vis_ball;
            Vision_GetBallState(&vision_uart, now, &vis_ball);
            long target_01mm = scaled_motion(ball_balance.target_mm, 10.0f);
            length = snprintf(line, sizeof line, "MBAL,1,%d,%ld,%u,%ld,%u,%lu\n",
                              (int)vis_ball.ball_pos_01mm, target_01mm,
                              vis_ball.valid ? 1U : 0U, (long)ball_balance.cmd_cdeg,
                              ball_balance.enabled ? 1U : 0U,
                              (unsigned long)vis_ball.frame_count);
            if (send_formatted(false, line, sizeof line, length) == 0) {
                last_mbal = now;
            }
        }
        {
            MotionTaskInfo m_task;
            MotionSeqInfo m_seq;
            bool task_ok = Motion_ReadTask(&m_task);
            bool seq_ok = Motion_ReadSeq(&m_seq);
            bool seq_running = seq_ok && m_seq.state == MOTION_SEQ_RUNNING;
            bool task_running = task_ok && m_task.state == MOTION_STATE_RUNNING;
            bool is_running = task_running || seq_running;
            if (seq_running) {
                last_run_was_seq = true;
            } else if (task_running) {
                last_run_was_seq = false;
            }
            if (is_running) {
                if (!run_timer_active) {
                    run_timer_active = true;
                    run_start_us = now;
                }
                run_elapsed_ms = (uint32_t)(now - run_start_us) / 1000U;
            } else if (run_timer_active) {
                run_elapsed_ms = (uint32_t)(now - run_start_us) / 1000U;
                run_timer_active = false;
            }
            {
                const uint32_t ind_now_ms = now / 1000U;
                const bool task_done_edge = prev_is_running && !is_running &&
                    ((last_run_was_seq && seq_ok && m_seq.state == MOTION_SEQ_DONE) ||
                     (!last_run_was_seq && task_ok && m_task.state == MOTION_STATE_DONE));
                const bool fault_now = !motor_ready ||
                    (task_ok && m_task.state == MOTION_STATE_FAILED) ||
                    (seq_ok && m_seq.state == MOTION_SEQ_FAILED);
                const bool active_now = is_running || ball_balance.enabled;
                const uint8_t ind_state = fault_now ? 2U : (active_now ? 1U : 0U);
                if (ind_state != prev_ind_state) {
                    const IndLedPattern pat = ind_state == 2U ? IND_LED_BLINK_FAST
                                            : (ind_state == 1U ? IND_LED_ON : IND_LED_BLINK_SLOW);
                    BoardIndicator_SetLed(&board_indicator, pat, ind_now_ms);
                    if (ind_state == 2U && prev_ind_state == 1U) {
                        BoardIndicator_SetBeep(&board_indicator, IND_BEEP_DOUBLE, ind_now_ms);
                    }
                    prev_ind_state = ind_state;
                }
                if (task_done_edge) {
                    BoardIndicator_SetBeep(&board_indicator, IND_BEEP_SHORT, ind_now_ms);
                }
                prev_is_running = is_running;
            }
            if ((uint32_t)(now - last_oled_render) >= 100000U) {
                last_oled_render += ((uint32_t)(now - last_oled_render) / 100000U) * 100000U;
                OledH26Status h26 = {0};
                h26.elapsed_ms = run_elapsed_ms;
                if (seq_running) {
                    h26.task_id = 4U; /* SEQ */
                    h26.state = 1U;
                } else if (last_run_was_seq && seq_ok && m_seq.state != MOTION_SEQ_IDLE) {
                    h26.task_id = 4U; /* SEQ */
                    h26.state = (uint8_t)m_seq.state;
                } else if (task_ok) {
                    h26.task_id = (uint8_t)m_task.mode;
                    h26.state = (uint8_t)m_task.state;
                }
                Oled_RenderH26Status(&oled, &h26);
            }
        }
        Oled_Poll(&oled, now);
        if (motor_ready) motor_telemetry_service(micros(), line, sizeof line);
        if (motor_ready && H24_IsRunning(&h24_mission)) {
            uint32_t h24_now = micros();
            MotorSpeedState hs = {0};
            if (!Motor_SpeedReadState(h24_now, &hs) || !hs.running ||
                hs.fault != MOTOR_SPEED_FAULT_NONE) {
                H24_Stop(&h24_mission, H24_FAIL_STOPPED);
                (void)Motor_SpeedSetTargets(0.0f, 0.0f);
                Motor_SpeedStop();
            } else if ((uint32_t)(h24_now - last_h24_step_us) >= 10000U) {
                uint32_t du = h24_now - last_h24_step_us;
                last_h24_step_us = h24_now;
                MotionOdometry odom = {0};
                (void)Motion_ReadOdometry(&odom);
                MotorSpeedConfig scfg = {0};
                (void)Motor_SpeedReadConfig(&scfg);
                const bool gfresh = latest_gray_valid && (uint32_t)(h24_now - latest_gray_us) <= 35000U;
                const uint8_t gmask = gfresh ? latest_gray_bits : 0U;
                uint8_t gcnt = 0U;
                float gsum = 0.0f;
                for (unsigned gi = 0U; gi < 8U; ++gi) {
                    if ((gmask & (uint8_t)(1U << gi)) != 0U) {
                        ++gcnt;
                        gsum += (float)gi - 3.5f;
                    }
                }
                const H24Input h24_in = {
                    .dist_mm = odom.dist_mm,
                    .yaw_deg = imu.yaw_continuous_deg,
                    .gz_dps = imu.gyro_dps[2],
                    .imu_valid = motion_imu_ready(h24_now),
                    .gray_active_count = gcnt,
                    .gray_pos = gcnt > 0U ? (gsum / (float)gcnt) : 0.0f,
                    .dt_s = (float)du * 1e-6f,
                    .now_us = h24_now,
                    .heading_invert = scfg.heading_invert,
                };
                H24Output h24_out;
                H24_Step(&h24_mission, &h24_in, &h24_out);
                if (h24_out.vertex_pulse) {
                    BoardIndicator_SetBeep(&board_indicator, IND_BEEP_SHORT, h24_now / 1000U);
                }
                BoardIndicator_SetLed(&board_indicator,
                    h24_out.indicator_on ? IND_LED_ON : IND_LED_BLINK_SLOW, h24_now / 1000U);
                if (h24_out.brake) {
                    (void)Motor_SpeedSetTargets(0.0f, 0.0f);
                    Motor_SpeedStop();
                } else {
                    (void)Motor_SpeedSetTargets(h24_out.target_rpm_a, h24_out.target_rpm_b);
                }
            }
        }
        if (imu.ready && (uint32_t)(now - last_imu) >= 20000U) {
            last_imu += ((uint32_t)(now - last_imu) / 20000U) * 20000U;
            uint16_t n = imu660rb_format_telemetry(&imu, sequence, line, sizeof line);
            if (n && tx_enqueue_irqsafe(false, line, n) == 0) ++sequence;
        }
        if (latest_gray_valid &&
            (!have_gray_report || latest_gray_bits != reported_gray_bits ||
             (uint32_t)(now - last_gray_report) >= 100000U)) {
            if (tx.low_count < IMU_TX_LOW_SLOTS) {
                char bits[9];
                for (unsigned i = 0; i < 8U; ++i)
                    bits[i] = (char)('0' + ((latest_gray_bits >> i) & 1U));
                bits[8] = '\0';
                length = snprintf(line, sizeof line, "GRAY X1..X8=%s LOG seq=%lu uptime_ms=%lu\n",
                                  bits, (unsigned long)gray_sequence, (unsigned long)(latest_gray_us / 1000U));
                if (send_formatted(false, line, sizeof line, length) == 0) {
                    ++gray_sequence;
                    last_gray_report = now;
                    reported_gray_bits = latest_gray_bits;
                    have_gray_report = true;
                }
            } else {
                /* Count the report skipped before enqueue in the existing ITX statistic. */
                tx_note_low_drop_irqsafe();
            }
        }
        if ((uint32_t)(now - last_stats) >= 1000000U) {
            last_stats = now;
            uint32_t hw=rx_hw_errors, full=rx_buffer_full;
            if (hw != reported_hw_errors || full != reported_rx_full) {
                length = snprintf(line, sizeof line, "IRX,1,0,%lu,%lu\n",
                                  (unsigned long)hw, (unsigned long)full);
                if (length > 0 && (size_t)length < sizeof line) {
                    size_t used = (size_t)length;
                    if (full != reported_rx_full) {
                        int appended = snprintf(line + used, sizeof line - used,
                                                "IERR,1,0,%u,%lu\n",
                                                (unsigned)IMU_E_UART_RX_FULL, (unsigned long)full);
                        if (appended > 0 && (size_t)appended < sizeof line - used) used += (size_t)appended;
                        else used = sizeof line;
                    }
                    if (hw != reported_hw_errors && used < sizeof line) {
                        int appended = snprintf(line + used, sizeof line - used,
                                                "IERR,1,0,%u,%lu\n",
                                                (unsigned)IMU_E_UART_RX_ERROR, (unsigned long)hw);
                        if (appended > 0 && (size_t)appended < sizeof line - used) used += (size_t)appended;
                        else used = sizeof line;
                    }
                    if (used < sizeof line && send_formatted(true, line, sizeof line, (int)used) == 0) {
                        reported_hw_errors = hw;
                        reported_rx_full = full;
                    }
                }
            }
            if (reported_high != tx.high_dropped || reported_low != tx.low_dropped) {
                uint32_t h=tx.high_dropped, l=tx.low_dropped;
                length = snprintf(line, sizeof line, "ITX,1,0,%lu,%lu\n",
                                  (unsigned long)h, (unsigned long)l);
                if (length > 0 && (size_t)length < sizeof line) {
                    size_t used = (size_t)length;
                    if (l != reported_low) {
                        int appended = snprintf(line + used, sizeof line - used,
                                                "IERR,1,0,%u,%lu\n",
                                                (unsigned)IMU_E_TX_LOW_DROPPED, (unsigned long)l);
                        if (appended > 0 && (size_t)appended < sizeof line - used) used += (size_t)appended;
                        else used = sizeof line;
                    }
                    if (h != reported_high && used < sizeof line) {
                        int appended = snprintf(line + used, sizeof line - used,
                                                "IERR,1,0,%u,%lu\n",
                                                (unsigned)IMU_E_TX_HIGH_FULL, (unsigned long)h);
                        if (appended > 0 && (size_t)appended < sizeof line - used) used += (size_t)appended;
                        else used = sizeof line;
                    }
                    if (used < sizeof line && send_formatted(true, line, sizeof line, (int)used) == 0) {
                        reported_high = h;
                        reported_low = l;
                    }
                }
            }
        }
        if (motor_ready && (uint32_t)(now - last_motor_stats) >= 1000000U &&
            tx.low_count < IMU_TX_LOW_SLOTS) {
            length = snprintf(line, sizeof line, "MPIDSTAT,1,%lu,%lu,%lu,%lu\n", (unsigned long)now,
                              (unsigned long)motor_sequence, (unsigned long)motor_frames_queued,
                              (unsigned long)(uint32_t)(motor_sequence - motor_frames_queued));
            if (send_formatted(false, line, sizeof line, length) == 0) {
                last_motor_stats = now;
            }
        }
    }
}
