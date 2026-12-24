#include "zdt_x42s.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t g_tx[64];
static size_t g_tx_len;

static uint32_t g_mock_now_us;
static uint32_t g_last_delay_us;
static unsigned g_delay_calls;

static uint32_t mock_now_us(void *ctx)
{
    (void)ctx;
    return g_mock_now_us;
}

static void mock_delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    g_last_delay_us = us;
    ++g_delay_calls;
    g_mock_now_us += us;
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

    /* Fast pos init */
    assert(ZdtX42s_FastPosInit(&dev, 300U, 10U, true));
    assert(g_tx_len == 8U && g_tx[0] == 0x01U && g_tx[1] == 0xF1U && g_tx[7] == 0x6BU);

    /* Move +18.00 deg -> clamped to default +10.00 deg (+89 pulses). */
    assert(ZdtX42s_FastPosMoveCdeg(&dev, 1800));
    assert(dev.last_clamped);
    assert(dev.last_target_cdeg == 1000);
    assert(dev.last_pulses == 89);
    const uint8_t exp_move[7] = {0x01U, 0xFCU, 0x00U, 0x00U, 0x00U, 0x59U, 0x6BU};
    assert(g_tx_len == 7U && memcmp(g_tx, exp_move, 7U) == 0);

    /* Soft limit clamp: -40.00 deg -> clamped to -10.00 deg (-89 pulses). */
    assert(ZdtX42s_FastPosMoveCdeg(&dev, -4000));
    assert(dev.last_clamped);
    assert(dev.last_target_cdeg == -1000);
    assert(dev.last_pulses == -89);
    assert(g_tx_len == 7U && g_tx[1] == 0xFCU && g_tx[6] == 0x6BU);

    /* Inter-frame gap test: <2 ms delays only remaining delta; >=20 ms skips delay. */
    g_mock_now_us = 10000U;
    g_last_delay_us = 0U;
    g_delay_calls = 0U;
    ZdtX42s timed_dev;
    ZdtX42sPort timed_port = {
        .uart_write = mock_uart_write,
        .delay_us = mock_delay_us,
        .now_us = mock_now_us,
        .ctx = NULL,
    };
    ZdtX42s_Init(&timed_dev, &timed_port, NULL);
    assert(ZdtX42s_FastPosMoveCdeg(&timed_dev, 100));
    assert(g_delay_calls == 0U);
    g_mock_now_us = 10500U; /* elapsed = 500 us < 2000 us -> wait 1500 us */
    assert(ZdtX42s_FastPosMoveCdeg(&timed_dev, 200));
    assert(g_delay_calls == 1U && g_last_delay_us == 1500U);
    g_mock_now_us += 20000U; /* elapsed = 20000 us >= 2000 us -> zero wait */
    assert(ZdtX42s_FastPosMoveCdeg(&timed_dev, 300));
    assert(g_delay_calls == 1U);

    /* Dynamic soft limit update and validation */
    assert(!ZdtX42s_SetLimitCdeg(&dev, 1000, 1000));
    assert(!ZdtX42s_SetLimitCdeg(&dev, -3000, 1000));
    assert(ZdtX42s_SetLimitCdeg(&dev, -1500, 1500));
    assert(ZdtX42s_FastPosMoveCdeg(&dev, 1200));
    assert(!dev.last_clamped && dev.last_target_cdeg == 1200);

    /* Deduplicated move skips redundant UART frames when target pulses are unchanged */
    uint32_t tx_before = dev.tx_ok;
    assert(ZdtX42s_FastPosMoveCdegIfChanged(&dev, 1200));
    assert(dev.tx_ok == tx_before);
    assert(ZdtX42s_FastPosMoveCdegIfChanged(&dev, 1250));
    assert(dev.tx_ok == tx_before + 1U && dev.last_target_cdeg == 1250);

    /* EmergencyStop must invalidate fast_pos_inited so caller re-inits before fast moves */
    assert(dev.fast_pos_inited);
    assert(ZdtX42s_EmergencyStop(&dev));
    assert(!dev.fast_pos_inited);

    printf("test_zdt_x42s PASS\n");
    return 0;
}
