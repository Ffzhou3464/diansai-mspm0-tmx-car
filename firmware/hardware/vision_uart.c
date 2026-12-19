#include "vision_uart.h"
#include <string.h>

#ifndef VISION_UART_HOST_TEST
#include "ti_msp_dl_config.h"
#define VISION_UART_INST UART2
#define VISION_TX_IOMUX IOMUX_PINCM43
#define VISION_TX_FUNC IOMUX_PINCM43_PF_UART2_TX
#define VISION_RX_IOMUX IOMUX_PINCM44
#define VISION_RX_FUNC IOMUX_PINCM44_PF_UART2_RX
#define VISION_GPIO_PORT GPIOB
#define VISION_RX_ERR_MASK (DL_UART_ERROR_OVERRUN | DL_UART_ERROR_BREAK | DL_UART_ERROR_PARITY | DL_UART_ERROR_FRAMING)
static volatile uint8_t s_vis_ring[VISION_RX_RING_SIZE];
static volatile unsigned s_vis_head, s_vis_tail;
static volatile uint32_t s_vis_hw_errors, s_vis_overflows;
static volatile bool s_vis_fault;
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
    out_state->rx_hw_errors = vis->rx_hw_errors;
    out_state->rx_overflows = vis->rx_overflows;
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
    DL_UART_Main_setRXFIFOThreshold(VISION_UART_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    s_vis_head = 0U;
    s_vis_tail = 0U;
    s_vis_hw_errors = 0U;
    s_vis_overflows = 0U;
    s_vis_fault = false;
    while (!DL_UART_Main_isRXFIFOEmpty(VISION_UART_INST)) (void)DL_UART_Main_receiveData(VISION_UART_INST);
    DL_UART_Main_clearInterruptStatus(VISION_UART_INST,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR);
    DL_UART_Main_enableInterrupt(VISION_UART_INST,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR);
    NVIC_ClearPendingIRQ(UART2_INT_IRQn);
    NVIC_EnableIRQ(UART2_INT_IRQn);
    DL_UART_Main_enable(VISION_UART_INST);
}

void UART2_IRQHandler(void)
{
    for (unsigned i = 0U; i < 16U && !DL_UART_Main_isRXFIFOEmpty(VISION_UART_INST); ++i) {
        uint32_t raw = VISION_UART_INST->RXDATA;
        if ((raw & VISION_RX_ERR_MASK) != 0U) {
            ++s_vis_hw_errors;
            s_vis_fault = true;
            continue;
        }
        unsigned next = (s_vis_head + 1U) % VISION_RX_RING_SIZE;
        if (next == s_vis_tail) {
            ++s_vis_overflows;
            s_vis_fault = true;
            continue;
        }
        s_vis_ring[s_vis_head] = (uint8_t)raw;
        s_vis_head = next;
    }
    DL_UART_Main_clearInterruptStatus(VISION_UART_INST,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR);
    if (!DL_UART_Main_isRXFIFOEmpty(VISION_UART_INST)) {
        NVIC_SetPendingIRQ(UART2_INT_IRQn);
    }
}

void Vision_Mspm0Poll(VisionUart *vis, uint32_t now_us)
{
    if (!vis) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool fault = s_vis_fault;
    if (fault) {
        s_vis_tail = s_vis_head;
        s_vis_fault = false;
    }
    vis->rx_hw_errors = s_vis_hw_errors;
    vis->rx_overflows = s_vis_overflows;
    __set_PRIMASK(primask);
    if (fault) {
        vis->state = 0U;
    }
    for (unsigned i = 0U; i < VISION_RX_RING_SIZE && s_vis_tail != s_vis_head; ++i) {
        uint8_t b = s_vis_ring[s_vis_tail];
        s_vis_tail = (s_vis_tail + 1U) % VISION_RX_RING_SIZE;
        (void)Vision_FeedByte(vis, b, now_us);
    }
}
#endif
