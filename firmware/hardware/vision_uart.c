#include "vision_uart.h"
#include <string.h>

#ifndef VISION_UART_HOST_TEST
#include "ti_msp_dl_config.h"
#ifdef VISION_USE_UART2
#define VISION_UART_INST UART2
#define VISION_TX_IOMUX IOMUX_PINCM43
#define VISION_TX_FUNC IOMUX_PINCM43_PF_UART2_TX
#define VISION_RX_IOMUX IOMUX_PINCM44
#define VISION_RX_FUNC IOMUX_PINCM44_PF_UART2_RX
#define VISION_GPIO_PORT GPIOB
#else
#define VISION_UART_INST UART0
#define VISION_TX_IOMUX IOMUX_PINCM21
#define VISION_TX_FUNC IOMUX_PINCM21_PF_UART0_TX
#define VISION_RX_IOMUX IOMUX_PINCM22
#define VISION_RX_FUNC IOMUX_PINCM22_PF_UART0_RX
#define VISION_GPIO_PORT GPIOA
#endif
#endif

void Vision_Init(VisionUart *vis, uint32_t timeout_us)
{
    if (!vis) return;
    memset(vis, 0, sizeof *vis);
    vis->timeout_us = timeout_us ? timeout_us : VISION_DEFAULT_TIMEOUT_US;
}

bool Vision_FeedByte(VisionUart *vis, uint8_t byte, uint32_t now_us)
{
    if (!vis) return false;
    switch (vis->state) {
    case 0U:
        if (byte == VISION_FRAME_HEAD0) {
            vis->buf[0] = byte;
            vis->state = 1U;
        }
        return false;
    case 1U:
        if (byte == VISION_FRAME_HEAD1) {
            vis->buf[1] = byte;
            vis->state = 2U;
        } else if (byte == VISION_FRAME_HEAD0) {
            vis->buf[0] = byte;
            vis->state = 1U;
        } else {
            vis->state = 0U;
        }
        return false;
    default:
        vis->buf[vis->state++] = byte;
        if (vis->state < VISION_FRAME_LEN) return false;
        vis->state = 0U;
        uint8_t sum = (uint8_t)(vis->buf[2] + vis->buf[3] + vis->buf[4] +
                                vis->buf[5] + vis->buf[6]);
        if (sum != vis->buf[7]) {
            ++vis->checksum_errors;
            return false;
        }
        uint16_t raw = (uint16_t)vis->buf[2] | ((uint16_t)vis->buf[3] << 8U);
        vis->ball_pos_01mm = (int16_t)raw;
        vis->valid = vis->buf[4] != 0U;
        vis->have_frame = true;
        vis->last_frame_us = now_us;
        ++vis->frame_count;
        return true;
    }
}

void Vision_GetBallState(const VisionUart *vis, uint32_t now_us, VisionBallState *out_state)
{
    if (!out_state) return;
    memset(out_state, 0, sizeof *out_state);
    if (!vis) return;
    out_state->ball_pos_01mm = vis->ball_pos_01mm;
    out_state->last_frame_us = vis->last_frame_us;
    out_state->frame_count = vis->frame_count;
    out_state->checksum_errors = vis->checksum_errors;
    out_state->fresh = vis->have_frame &&
                       ((uint32_t)(now_us - vis->last_frame_us) <= vis->timeout_us);
    out_state->valid = out_state->fresh && vis->valid;
}

#ifndef VISION_UART_HOST_TEST
void Vision_Mspm0Init(void)
{
    DL_GPIO_enablePower(VISION_GPIO_PORT);
    DL_UART_Main_reset(VISION_UART_INST);
    DL_UART_Main_enablePower(VISION_UART_INST);
    delay_cycles(16U);
    DL_GPIO_initPeripheralOutputFunction(VISION_TX_IOMUX, VISION_TX_FUNC);
    DL_GPIO_initPeripheralInputFunction(VISION_RX_IOMUX, VISION_RX_FUNC);
    const DL_UART_Main_ClockConfig clk = {
        .clockSel = DL_UART_MAIN_CLOCK_BUSCLK,
        .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
    };
    const DL_UART_Main_Config cfg = {
        .mode = DL_UART_MAIN_MODE_NORMAL,
        .direction = DL_UART_MAIN_DIRECTION_TX_RX,
        .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity = DL_UART_MAIN_PARITY_NONE,
        .wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits = DL_UART_MAIN_STOP_BITS_ONE,
    };
    DL_UART_Main_setClockConfig(VISION_UART_INST, &clk);
    DL_UART_Main_init(VISION_UART_INST, &cfg);
    DL_UART_Main_setOversampling(VISION_UART_INST, DL_UART_OVERSAMPLING_RATE_16X);
    /* 40 MHz ULPCLK / (16 * (21 + 45/64)) = 115200 bps */
    DL_UART_Main_setBaudRateDivisor(VISION_UART_INST, 21U, 45U);
    DL_UART_Main_enableFIFOs(VISION_UART_INST);
    DL_UART_Main_enable(VISION_UART_INST);
}

void Vision_Mspm0Poll(VisionUart *vis, uint32_t now_us)
{
    if (!vis) return;
    for (unsigned i = 0U; i < 32U && !DL_UART_Main_isRXFIFOEmpty(VISION_UART_INST); ++i) {
        uint8_t b = DL_UART_Main_receiveData(VISION_UART_INST);
        (void)Vision_FeedByte(vis, b, now_us);
    }
}
#endif
