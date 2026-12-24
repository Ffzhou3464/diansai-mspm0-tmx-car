#include "zdt_x42s.h"
#include <string.h>

#ifndef ZDT_X42S_HOST_TEST
#include "ti_msp_dl_config.h"
#endif

static bool send_frame(ZdtX42s *dev, const uint8_t *frame, size_t len)
{
    if (!dev || !dev->port.uart_write || !frame || len == 0U) return false;
    if (dev->has_sent_frame && dev->port.delay_us) {
        if (dev->port.now_us) {
            uint32_t elapsed = (uint32_t)(dev->port.now_us(dev->port.ctx) - dev->last_tx_us);
            if (elapsed < ZDT_X42S_MIN_FRAME_GAP_US) {
                dev->port.delay_us(dev->port.ctx, ZDT_X42S_MIN_FRAME_GAP_US - elapsed);
            }
        } else {
            dev->port.delay_us(dev->port.ctx, ZDT_X42S_MIN_FRAME_GAP_US);
        }
    }
    if (dev->port.uart_write(dev->port.ctx, frame, len)) {
        dev->has_sent_frame = true;
        if (dev->port.now_us) {
            dev->last_tx_us = dev->port.now_us(dev->port.ctx);
        }
        ++dev->tx_ok;
        return true;
    }
    ++dev->tx_err;
    return false;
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
    bool ok = send_frame(dev, frame, sizeof frame);
    if (ok) dev->enabled = enable;
    return ok;
}

bool ZdtX42s_HomeSingleTurn(ZdtX42s *dev)
{
    if (!dev) return false;
    const uint8_t frame[5] = {dev->config.addr, 0x9AU, 0x00U, 0x00U, ZDT_X42S_CHECKSUM};
    return send_frame(dev, frame, sizeof frame);
}

bool ZdtX42s_SaveZero(ZdtX42s *dev)
{
    if (!dev) return false;
    const uint8_t frame[5] = {dev->config.addr, 0x93U, 0x88U, 0x01U, ZDT_X42S_CHECKSUM};
    return send_frame(dev, frame, sizeof frame);
}

bool ZdtX42s_EmergencyStop(ZdtX42s *dev)
{
    if (!dev) return false;
    const uint8_t frame[5] = {dev->config.addr, 0xFEU, 0x98U, 0x00U, ZDT_X42S_CHECKSUM};
    bool ok = send_frame(dev, frame, sizeof frame);
    if (ok) {
        dev->fast_pos_inited = false;
    }
    return ok;
}

bool ZdtX42s_FastPosInit(ZdtX42s *dev, uint16_t speed_rpm, uint8_t acc, bool absolute)
{
    if (!dev) return false;
    const uint8_t frame[8] = {
        dev->config.addr,
        0xF1U,
        0x00U,
        (uint8_t)((speed_rpm >> 8U) & 0xFFU),
        (uint8_t)(speed_rpm & 0xFFU),
        acc,
        absolute ? 0x01U : 0x00U,
        ZDT_X42S_CHECKSUM,
    };
    bool ok = send_frame(dev, frame, sizeof frame);
    if (ok) dev->fast_pos_inited = true;
    return ok;
}

bool ZdtX42s_FastPosMoveCdeg(ZdtX42s *dev, int32_t angle_cdeg)
{
    if (!dev) return false;
    bool clamped = false;
    int32_t safe_cdeg = ZdtX42s_ClampCdeg(dev, angle_cdeg, &clamped);
    int32_t pulses = ZdtX42s_CdegToPulses(dev, safe_cdeg);
    uint32_t u = (uint32_t)pulses;
    const uint8_t frame[7] = {
        dev->config.addr,
        0xFCU,
        (uint8_t)((u >> 24U) & 0xFFU),
        (uint8_t)((u >> 16U) & 0xFFU),
        (uint8_t)((u >> 8U) & 0xFFU),
        (uint8_t)(u & 0xFFU),
        ZDT_X42S_CHECKSUM,
    };
    dev->last_clamped = clamped;
    dev->last_target_cdeg = safe_cdeg;
    dev->last_pulses = pulses;
    return send_frame(dev, frame, sizeof frame);
}

bool ZdtX42s_FastPosMoveCdegIfChanged(ZdtX42s *dev, int32_t angle_cdeg)
{
    if (!dev) return false;
    bool clamped = false;
    int32_t safe_cdeg = ZdtX42s_ClampCdeg(dev, angle_cdeg, &clamped);
    int32_t pulses = ZdtX42s_CdegToPulses(dev, safe_cdeg);
    if (dev->has_sent_frame && dev->fast_pos_inited && pulses == dev->last_pulses) {
        dev->last_clamped = clamped;
        dev->last_target_cdeg = safe_cdeg;
        return true;
    }
    return ZdtX42s_FastPosMoveCdeg(dev, angle_cdeg);
}

#ifndef ZDT_X42S_HOST_TEST
static void mspm0_delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    delay_cycles(us * (CPUCLK_FREQ / 1000000U));
}

static bool mspm0_uart3_write(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    for (size_t i = 0U; i < len; ++i) {
        /* 115200 bps takes ~86.8 us/byte (~6944 cycles @ 80 MHz); 4-byte TX FIFO
         * needs generous bounded wait when sending 6..8-byte control frames. */
        uint32_t spin = 30000U;
        while (DL_UART_Main_isTXFIFOFull(UART3)) {
            if (--spin == 0U) return false;
        }
        DL_UART_Main_transmitData(UART3, data[i]);
    }
    return true;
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
    DL_UART_Main_enable(UART3);
    return (ZdtX42sPort){.uart_write = mspm0_uart3_write, .delay_us = mspm0_delay_us, .now_us = NULL, .ctx = NULL};
}
#endif
