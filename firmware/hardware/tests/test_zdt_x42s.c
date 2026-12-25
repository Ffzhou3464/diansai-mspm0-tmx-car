#include "zdt_x42s.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t g_tx[64];
static size_t g_tx_len;
static uint32_t g_mock_now_us;

static uint32_t mock_now_us(void *ctx)
{
    (void)ctx;
    return g_mock_now_us;
}

static bool mock_uart_write(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (len > sizeof g_tx) return false;
    memcpy(g_tx, data, len);
    g_tx_len = len;
    return true;
}

int main(void)
{
    ZdtX42s dev;
    ZdtX42sPort port = {.uart_write = mock_uart_write, .ctx = NULL};
    ZdtX42s_Init(&dev, &port, NULL);
    assert(dev.config.pulses_per_rev == 12800U);

    /* Enable */
    assert(ZdtX42s_SetEnable(&dev, true));
    const uint8_t exp_en[6] = {0x01U, 0xF3U, 0xABU, 0x01U, 0x00U, 0x6BU};
    assert(g_tx_len == 6U && memcmp(g_tx, exp_en, 6U) == 0);

    /* Single-turn nearest homing */
    assert(ZdtX42s_HomeSingleTurn(&dev));
    const uint8_t exp_home[5] = {0x01U, 0x9AU, 0x00U, 0x00U, 0x6BU};
    assert(g_tx_len == 5U && memcmp(g_tx, exp_home, 5U) == 0);

    /* Save zero */
    assert(ZdtX42s_SaveZero(&dev));
    const uint8_t exp_save[5] = {0x01U, 0x93U, 0x88U, 0x01U, 0x6BU};
    assert(g_tx_len == 5U && memcmp(g_tx, exp_save, 5U) == 0);

    /* Position profile sets local RAM state without emitting a UART frame. */
    uint32_t tx_before_prof = dev.tx_ok;
    assert(ZdtX42s_SetPosProfile(&dev, 300U, 200U, true));
    assert(dev.pos_ready && dev.tx_ok == tx_before_prof);

    /* Move +18.00 deg -> clamped to +10.00 deg (+356 pulses @ 12800 PPR = 0x00000164). */
    assert(ZdtX42s_PosMoveCdeg(&dev, 1800));
    assert(dev.last_clamped);
    assert(dev.last_target_cdeg == 1000);
    assert(dev.last_pulses == 356);
    const uint8_t exp_move_pos[13] = {
        0x01U, 0xFDU, 0x00U, 0x01U, 0x2CU, 0xC8U,
        0x00U, 0x00U, 0x01U, 0x64U, 0x01U, 0x00U, 0x6BU,
    };
    assert(g_tx_len == 13U && memcmp(g_tx, exp_move_pos, 13U) == 0);

    /* Move -40.00 deg -> clamped to -10.00 deg (dir=0x01, unsigned magnitude 0x00000164). */
    assert(ZdtX42s_PosMoveCdeg(&dev, -4000));
    assert(dev.last_clamped);
    assert(dev.last_target_cdeg == -1000);
    assert(dev.last_pulses == -356);
    const uint8_t exp_move_neg[13] = {
        0x01U, 0xFDU, 0x01U, 0x01U, 0x2CU, 0xC8U,
        0x00U, 0x00U, 0x01U, 0x64U, 0x01U, 0x00U, 0x6BU,
    };
    assert(g_tx_len == 13U && memcmp(g_tx, exp_move_neg, 13U) == 0);

    /* Non-blocking inter-frame gap queue + latest-position coalescing via Poll. */
    g_mock_now_us = 10000U;
    ZdtX42s timed_dev;
    ZdtX42sPort timed_port = {
        .uart_write = mock_uart_write,
        .now_us = mock_now_us,
        .ctx = NULL,
    };
    ZdtX42s_Init(&timed_dev, &timed_port, NULL);
    assert(ZdtX42s_PosMoveCdeg(&timed_dev, 100));
    assert(timed_dev.tx_ok == 1U && timed_dev.q_count == 0U);
    assert(timed_dev.tx_gap_us == 2000U + 13U * 90U);

    g_mock_now_us = 10500U;
    assert(ZdtX42s_PosMoveCdeg(&timed_dev, 200));
    assert(timed_dev.tx_ok == 1U && timed_dev.q_count == 1U);

    g_mock_now_us = 11000U;
    assert(ZdtX42s_PosMoveCdeg(&timed_dev, 300));
    assert(timed_dev.tx_ok == 1U && timed_dev.q_count == 1U && timed_dev.tx_coalesced == 1U);

    ZdtX42s_Poll(&timed_dev, 13000U); /* elapsed 3000 < 3170 */
    assert(timed_dev.tx_ok == 1U && timed_dev.q_count == 1U);

    ZdtX42s_Poll(&timed_dev, 13200U); /* elapsed 3200 >= 3170 */
    assert(timed_dev.tx_ok == 2U && timed_dev.q_count == 0U);
    assert(timed_dev.last_pulses == ZdtX42s_CdegToPulses(&timed_dev, 300));
    assert(g_tx_len == 13U && g_tx[1] == 0xFDU && g_tx[2] == 0x00U);

    /* EmergencyStop flushes queued position commands and queues/sends 0xFE 0x98. */
    g_mock_now_us = 13500U;
    assert(ZdtX42s_PosMoveCdeg(&timed_dev, 400));
    assert(timed_dev.q_count == 1U);
    assert(ZdtX42s_EmergencyStop(&timed_dev));
    assert(!timed_dev.pos_ready && !timed_dev.has_pos_cmd && timed_dev.q_count == 1U);
    ZdtX42s_Poll(&timed_dev, 16500U);
    assert(timed_dev.q_count == 0U);
    assert(g_tx_len == 5U && g_tx[1] == 0xFEU && g_tx[2] == 0x98U && g_tx[4] == 0x6BU);

    /* Dynamic soft limit update and validation */
    assert(!ZdtX42s_SetLimitCdeg(&dev, 1000, 1000));
    assert(!ZdtX42s_SetLimitCdeg(&dev, -3000, 1000));
    assert(ZdtX42s_SetLimitCdeg(&dev, -1500, 1500));
    assert(ZdtX42s_PosMoveCdeg(&dev, 1200));
    assert(!dev.last_clamped && dev.last_target_cdeg == 1200);

    /* Deduplicated move skips redundant UART frames when target pulses are unchanged */
    uint32_t tx_before = dev.tx_ok;
    assert(ZdtX42s_PosMoveCdegIfChanged(&dev, 1200));
    assert(dev.tx_ok == tx_before);
    assert(ZdtX42s_PosMoveCdegIfChanged(&dev, 1250));
    assert(dev.tx_ok == tx_before + 1U && dev.last_target_cdeg == 1250);

    /* EmergencyStop must invalidate pos_ready and has_pos_cmd */
    assert(dev.pos_ready && dev.has_pos_cmd);
    assert(ZdtX42s_EmergencyStop(&dev));
    assert(!dev.pos_ready && !dev.has_pos_cmd);

    /* RX 4-byte Emm_V5 ack parser + resync */
    const uint8_t rx_ok[4] = {0x01U, 0xFDU, 0x02U, 0x6BU};
    const uint8_t rx_reached[4] = {0x01U, 0xFDU, 0x9FU, 0x6BU};
    const uint8_t rx_err[4] = {0x01U, 0xFDU, 0xE2U, 0x6BU};
    const uint8_t rx_noisy[6] = {0x01U, 0x99U, 0x01U, 0xFDU, 0x02U, 0x6BU};
    for (size_t i = 0U; i < sizeof rx_ok; ++i) ZdtX42s_FeedRxByte(&dev, rx_ok[i]);
    assert(dev.rx_ack_ok == 1U);
    for (size_t i = 0U; i < sizeof rx_reached; ++i) ZdtX42s_FeedRxByte(&dev, rx_reached[i]);
    assert(dev.rx_reached == 1U);
    for (size_t i = 0U; i < sizeof rx_err; ++i) ZdtX42s_FeedRxByte(&dev, rx_err[i]);
    assert(dev.rx_ack_err == 1U && dev.last_rx_err == 0xE2U);
    for (size_t i = 0U; i < sizeof rx_noisy; ++i) ZdtX42s_FeedRxByte(&dev, rx_noisy[i]);
    assert(dev.rx_ack_ok == 2U);

    printf("test_zdt_x42s PASS\n");
    return 0;
}
