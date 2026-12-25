#include "zdt_x42s.h"
#include <string.h>

#ifndef ZDT_X42S_HOST_TEST
#include "ti_msp_dl_config.h"
#define ZDT_UART3_TX_RING_SIZE 128U
#define ZDT_UART3_RX_RING_SIZE 64U
#define ZDT_UART3_RX_ERR_MASK \
    (DL_UART_ERROR_OVERRUN | DL_UART_ERROR_BREAK | DL_UART_ERROR_PARITY | DL_UART_ERROR_FRAMING)
static volatile uint8_t s_zdt_tx_ring[ZDT_UART3_TX_RING_SIZE];
static volatile unsigned s_zdt_tx_head, s_zdt_tx_tail;
static volatile uint8_t s_zdt_rx_ring[ZDT_UART3_RX_RING_SIZE];
static volatile unsigned s_zdt_rx_head, s_zdt_rx_tail;
#endif

static bool send_now(ZdtX42s *dev, const uint8_t *frame, size_t len, uint32_t now_us, bool has_now)
{
    if (dev->port.uart_write(dev->port.ctx, frame, len)) {
        dev->has_sent_frame = true;
        if (has_now) {
            dev->last_tx_us = now_us;
            dev->tx_gap_us = ZDT_X42S_MIN_FRAME_GAP_US + (uint32_t)len * ZDT_X42S_BYTE_TIME_US;
        }
        ++dev->tx_ok;
        return true;
    }
    ++dev->tx_err;
    return false;
}

static bool enqueue_frame(ZdtX42s *dev, const uint8_t *frame, size_t len,
                          bool is_pos, bool clear_queue)
{
    if (!dev || !dev->port.uart_write || !frame || len == 0U || len > ZDT_X42S_MAX_FRAME_LEN) {
        return false;
    }
    if (clear_queue) {
        dev->q_head = 0U;
        dev->q_tail = 0U;
        dev->q_count = 0U;
    }
    const bool has_now = (dev->port.now_us != NULL);
    const uint32_t now_us = has_now ? dev->port.now_us(dev->port.ctx) : 0U;
    const bool gap_ready = !dev->has_sent_frame || !has_now ||
                           ((uint32_t)(now_us - dev->last_tx_us) >= dev->tx_gap_us);
    if (dev->q_count == 0U && gap_ready) {
        return send_now(dev, frame, len, now_us, has_now);
    }
    /* Keep only the latest pending position frame so stale targets do not lag the loop. */
    if (is_pos && dev->q_count > 0U) {
        uint8_t tail_idx = (uint8_t)((dev->q_head + dev->q_count - 1U) % ZDT_X42S_QUEUE_SLOTS);
        if (dev->q_is_pos[tail_idx]) {
            memcpy(dev->q_frames[tail_idx], frame, len);
            dev->q_lens[tail_idx] = (uint8_t)len;
            ++dev->tx_coalesced;
            return true;
        }
    }
    if (dev->q_count >= ZDT_X42S_QUEUE_SLOTS) {
        ++dev->tx_err;
        return false;
    }
    memcpy(dev->q_frames[dev->q_tail], frame, len);
    dev->q_lens[dev->q_tail] = (uint8_t)len;
    dev->q_is_pos[dev->q_tail] = is_pos;
    dev->q_tail = (uint8_t)((dev->q_tail + 1U) % ZDT_X42S_QUEUE_SLOTS);
    ++dev->q_count;
    return true;
}

void ZdtX42s_Init(ZdtX42s *dev, const ZdtX42sPort *port, const ZdtX42sConfig *config)
{
    if (!dev || !port) return;
    memset(dev, 0, sizeof *dev);
    dev->port = *port;
    if (config) {
        dev->config = *config;
    } else {
        dev->config = (ZdtX42sConfig){
            .addr = ZDT_X42S_DEFAULT_ADDR,
            .pulses_per_rev = ZDT_X42S_DEFAULT_PPR,
            .min_cdeg = -ZDT_X42S_DEFAULT_LIMIT_CDEG,
            .max_cdeg = ZDT_X42S_DEFAULT_LIMIT_CDEG,
        };
    }
    if (dev->config.addr == 0U) dev->config.addr = ZDT_X42S_DEFAULT_ADDR;
    if (dev->config.pulses_per_rev == 0U) dev->config.pulses_per_rev = ZDT_X42S_DEFAULT_PPR;
    dev->speed_rpm = ZDT_X42S_DEFAULT_SPEED_RPM;
    dev->acc = ZDT_X42S_DEFAULT_ACC;
    dev->absolute = true;
}

bool ZdtX42s_SetLimitCdeg(ZdtX42s *dev, int32_t min_cdeg, int32_t max_cdeg)
{
    if (!dev || min_cdeg >= max_cdeg || min_cdeg < -2500 || max_cdeg > 2500) {
        return false;
    }
    dev->config.min_cdeg = min_cdeg;
    dev->config.max_cdeg = max_cdeg;
    return true;
}

int32_t ZdtX42s_ClampCdeg(const ZdtX42s *dev, int32_t angle_cdeg, bool *clamped)
{
    bool was_clamped = false;
    int32_t out = angle_cdeg;
    if (dev) {
        if (out < dev->config.min_cdeg) {
            out = dev->config.min_cdeg;
            was_clamped = true;
        } else if (out > dev->config.max_cdeg) {
            out = dev->config.max_cdeg;
            was_clamped = true;
        }
    }
    if (clamped) *clamped = was_clamped;
    return out;
}

int32_t ZdtX42s_CdegToPulses(const ZdtX42s *dev, int32_t angle_cdeg)
{
    uint32_t ppr = dev ? dev->config.pulses_per_rev : ZDT_X42S_DEFAULT_PPR;
    int64_t num = (int64_t)angle_cdeg * (int64_t)ppr;
    if (num >= 0) num += 18000;
    else num -= 18000;
    return (int32_t)(num / 36000);
}

bool ZdtX42s_SetEnable(ZdtX42s *dev, bool enable)
{
    if (!dev) return false;
    const uint8_t frame[6] = {
        dev->config.addr, 0xF3U, 0xABU, enable ? 0x01U : 0x00U, 0x00U, ZDT_X42S_CHECKSUM,
    };
    bool ok = enqueue_frame(dev, frame, sizeof frame, false, false);
    if (ok) dev->enabled = enable;
    return ok;
}

bool ZdtX42s_HomeSingleTurn(ZdtX42s *dev)
{
    if (!dev) return false;
    const uint8_t frame[5] = {dev->config.addr, 0x9AU, 0x00U, 0x00U, ZDT_X42S_CHECKSUM};
    bool ok = enqueue_frame(dev, frame, sizeof frame, false, false);
    if (ok) dev->has_pos_cmd = false;
    return ok;
}

bool ZdtX42s_SaveZero(ZdtX42s *dev)
{
    if (!dev) return false;
    const uint8_t frame[5] = {dev->config.addr, 0x93U, 0x88U, 0x01U, ZDT_X42S_CHECKSUM};
    bool ok = enqueue_frame(dev, frame, sizeof frame, false, false);
    if (ok) dev->has_pos_cmd = false;
    return ok;
}

bool ZdtX42s_EmergencyStop(ZdtX42s *dev)
{
    if (!dev) return false;
    const uint8_t frame[5] = {dev->config.addr, 0xFEU, 0x98U, 0x00U, ZDT_X42S_CHECKSUM};
    bool ok = enqueue_frame(dev, frame, sizeof frame, false, true);
    if (ok) {
        dev->pos_ready = false;
        dev->has_pos_cmd = false;
    }
    return ok;
}

bool ZdtX42s_SetPosProfile(ZdtX42s *dev, uint16_t speed_rpm, uint8_t acc, bool absolute)
{
    if (!dev || speed_rpm == 0U) return false;
    dev->speed_rpm = speed_rpm;
    dev->acc = acc;
    dev->absolute = absolute;
    dev->pos_ready = true;
    return true;
}

bool ZdtX42s_PosMoveCdeg(ZdtX42s *dev, int32_t angle_cdeg)
{
    if (!dev) return false;
    bool clamped = false;
    int32_t safe_cdeg = ZdtX42s_ClampCdeg(dev, angle_cdeg, &clamped);
    int32_t pulses = ZdtX42s_CdegToPulses(dev, safe_cdeg);
    /* Standard Emm_V5 0xFD uses explicit direction + unsigned magnitude. */
    const uint8_t dir = (pulses < 0) ? 0x01U : 0x00U;
    const uint32_t abs_pulses = (pulses < 0) ? (uint32_t)(-(int64_t)pulses) : (uint32_t)pulses;
    const uint8_t frame[13] = {
        dev->config.addr,
        0xFDU,
        dir,
        (uint8_t)((dev->speed_rpm >> 8U) & 0xFFU),
        (uint8_t)(dev->speed_rpm & 0xFFU),
        dev->acc,
        (uint8_t)((abs_pulses >> 24U) & 0xFFU),
        (uint8_t)((abs_pulses >> 16U) & 0xFFU),
        (uint8_t)((abs_pulses >> 8U) & 0xFFU),
        (uint8_t)(abs_pulses & 0xFFU),
        dev->absolute ? 0x01U : 0x00U,
        0x00U,
        ZDT_X42S_CHECKSUM,
    };
    bool ok = enqueue_frame(dev, frame, sizeof frame, true, false);
    if (ok) {
        dev->last_clamped = clamped;
        dev->last_target_cdeg = safe_cdeg;
        dev->last_pulses = pulses;
        dev->has_pos_cmd = true;
        dev->pos_ready = true;
    }
    return ok;
}

bool ZdtX42s_PosMoveCdegIfChanged(ZdtX42s *dev, int32_t angle_cdeg)
{
    if (!dev) return false;
    bool clamped = false;
    int32_t safe_cdeg = ZdtX42s_ClampCdeg(dev, angle_cdeg, &clamped);
    int32_t pulses = ZdtX42s_CdegToPulses(dev, safe_cdeg);
    if (dev->has_pos_cmd && dev->pos_ready && pulses == dev->last_pulses) {
        dev->last_clamped = clamped;
        dev->last_target_cdeg = safe_cdeg;
        return true;
    }
    return ZdtX42s_PosMoveCdeg(dev, angle_cdeg);
}

void ZdtX42s_Poll(ZdtX42s *dev, uint32_t now_us)
{
    if (!dev || !dev->port.uart_write || dev->q_count == 0U) return;
    if (dev->has_sent_frame && (uint32_t)(now_us - dev->last_tx_us) < dev->tx_gap_us) {
        return;
    }
    uint8_t idx = dev->q_head;
    if (send_now(dev, dev->q_frames[idx], dev->q_lens[idx], now_us, true)) {
        dev->q_head = (uint8_t)((dev->q_head + 1U) % ZDT_X42S_QUEUE_SLOTS);
        --dev->q_count;
    }
}

void ZdtX42s_FeedRxByte(ZdtX42s *dev, uint8_t byte)
{
    if (!dev) return;
    const uint8_t addr = dev->config.addr;
    if (dev->rx_pos == 0U) {
        if (byte == addr) {
            dev->rx_buf[0] = byte;
            dev->rx_pos = 1U;
        }
        return;
    }
    if (dev->rx_pos < 3U) {
        dev->rx_buf[dev->rx_pos++] = byte;
        return;
    }
    if (byte != ZDT_X42S_CHECKSUM) {
        if (dev->rx_buf[1] == addr) {
            dev->rx_buf[0] = dev->rx_buf[1];
            dev->rx_buf[1] = dev->rx_buf[2];
            dev->rx_buf[2] = byte;
            dev->rx_pos = 3U;
        } else if (dev->rx_buf[2] == addr) {
            dev->rx_buf[0] = dev->rx_buf[2];
            dev->rx_buf[1] = byte;
            dev->rx_pos = 2U;
        } else if (byte == addr) {
            dev->rx_buf[0] = byte;
            dev->rx_pos = 1U;
        } else {
            dev->rx_pos = 0U;
        }
        return;
    }
    const uint8_t status = dev->rx_buf[2];
    dev->rx_pos = 0U;
    if (status == 0x02U) {
        ++dev->rx_ack_ok;
    } else if (status == 0x9FU) {
        ++dev->rx_reached;
    } else if (status == 0xE2U || status == 0xEEU) {
        ++dev->rx_ack_err;
        dev->last_rx_err = status;
    }
}

#ifndef ZDT_X42S_HOST_TEST
static bool mspm0_uart3_write(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (!data || len == 0U) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    unsigned used = (s_zdt_tx_head - s_zdt_tx_tail) % ZDT_UART3_TX_RING_SIZE;
    unsigned free_space = (ZDT_UART3_TX_RING_SIZE - 1U) - used;
    if (len > free_space) {
        __set_PRIMASK(primask);
        return false;
    }
    for (size_t i = 0U; i < len; ++i) {
        s_zdt_tx_ring[s_zdt_tx_head] = data[i];
        s_zdt_tx_head = (s_zdt_tx_head + 1U) % ZDT_UART3_TX_RING_SIZE;
    }
    while (!DL_UART_Main_isTXFIFOFull(UART3) && s_zdt_tx_tail != s_zdt_tx_head) {
        DL_UART_Main_transmitData(UART3, s_zdt_tx_ring[s_zdt_tx_tail]);
        s_zdt_tx_tail = (s_zdt_tx_tail + 1U) % ZDT_UART3_TX_RING_SIZE;
    }
    if (s_zdt_tx_tail != s_zdt_tx_head) {
        DL_UART_Main_enableInterrupt(UART3, DL_UART_MAIN_INTERRUPT_TX);
    }
    __set_PRIMASK(primask);
    return true;
}

void UART3_IRQHandler(void)
{
    for (unsigned i = 0U; i < 16U && !DL_UART_Main_isRXFIFOEmpty(UART3); ++i) {
        uint32_t raw = UART3->RXDATA;
        if ((raw & ZDT_UART3_RX_ERR_MASK) != 0U) {
            continue;
        }
        unsigned next = (s_zdt_rx_head + 1U) % ZDT_UART3_RX_RING_SIZE;
        if (next != s_zdt_rx_tail) {
            s_zdt_rx_ring[s_zdt_rx_head] = (uint8_t)raw;
            s_zdt_rx_head = next;
        }
    }
    for (unsigned i = 0U; i < 8U && !DL_UART_Main_isTXFIFOFull(UART3); ++i) {
        if (s_zdt_tx_tail == s_zdt_tx_head) {
            DL_UART_Main_disableInterrupt(UART3, DL_UART_MAIN_INTERRUPT_TX);
            break;
        }
        DL_UART_Main_transmitData(UART3, s_zdt_tx_ring[s_zdt_tx_tail]);
        s_zdt_tx_tail = (s_zdt_tx_tail + 1U) % ZDT_UART3_TX_RING_SIZE;
    }
    DL_UART_Main_clearInterruptStatus(UART3,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR |
        DL_UART_MAIN_INTERRUPT_TX);
    if (!DL_UART_Main_isRXFIFOEmpty(UART3)) {
        NVIC_SetPendingIRQ(UART3_INT_IRQn);
    }
}

ZdtX42sPort ZdtX42s_Mspm0Port(void)
{
    DL_GPIO_enablePower(GPIOA);
    DL_UART_Main_reset(UART3);
    DL_UART_Main_enablePower(UART3);
    delay_cycles(16U);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM59, IOMUX_PINCM59_PF_UART3_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM55, IOMUX_PINCM55_PF_UART3_RX);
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
    DL_UART_Main_setClockConfig(UART3, &clk);
    DL_UART_Main_init(UART3, &cfg);
    DL_UART_Main_setOversampling(UART3, DL_UART_OVERSAMPLING_RATE_16X);
    /* 80 MHz / (16 * (43 + 26/64)) = 115207.2 bps (-0.008% vs 115200) */
    DL_UART_Main_setBaudRateDivisor(UART3, 43U, 26U);
    DL_UART_Main_enableFIFOs(UART3);
    DL_UART_Main_setRXFIFOThreshold(UART3, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART3, DL_UART_TX_FIFO_LEVEL_3_4_EMPTY);
    s_zdt_tx_head = 0U;
    s_zdt_tx_tail = 0U;
    s_zdt_rx_head = 0U;
    s_zdt_rx_tail = 0U;
    while (!DL_UART_Main_isRXFIFOEmpty(UART3)) {
        (void)DL_UART_Main_receiveData(UART3);
    }
    DL_UART_Main_clearInterruptStatus(UART3,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR |
        DL_UART_MAIN_INTERRUPT_TX);
    DL_UART_Main_disableInterrupt(UART3, DL_UART_MAIN_INTERRUPT_TX);
    DL_UART_Main_enableInterrupt(UART3,
        DL_UART_MAIN_INTERRUPT_RX | DL_UART_MAIN_INTERRUPT_RX_TIMEOUT_ERROR);
    NVIC_ClearPendingIRQ(UART3_INT_IRQn);
    NVIC_EnableIRQ(UART3_INT_IRQn);
    DL_UART_Main_enable(UART3);
    return (ZdtX42sPort){.uart_write = mspm0_uart3_write, .now_us = NULL, .ctx = NULL};
}

void ZdtX42s_Mspm0Poll(ZdtX42s *dev, uint32_t now_us)
{
    if (!dev) return;
    for (unsigned i = 0U; i < ZDT_UART3_RX_RING_SIZE && s_zdt_rx_tail != s_zdt_rx_head; ++i) {
        uint8_t b = s_zdt_rx_ring[s_zdt_rx_tail];
        s_zdt_rx_tail = (s_zdt_rx_tail + 1U) % ZDT_UART3_RX_RING_SIZE;
        ZdtX42s_FeedRxByte(dev, b);
    }
    ZdtX42s_Poll(dev, now_us);
}
#endif
