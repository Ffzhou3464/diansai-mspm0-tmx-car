#include "zdt_x42s.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t g_tx[64];
static size_t g_tx_len;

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

    printf("test_zdt_x42s PASS\n");
    return 0;
}
