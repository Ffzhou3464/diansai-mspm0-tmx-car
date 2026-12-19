#include "board_keys.h"
#include <assert.h>
#include <stdio.h>

static uint8_t g_mock_mask;

static uint8_t mock_read(void *ctx)
{
    (void)ctx;
    return g_mock_mask;
}

int main(void)
{
    /* Verify GPIOB active-low decode for PB0, PB1, PB4, PB10, PB11, PB12, PB21 */
    uint32_t all_high = 0xFFFFFFFFUL;
    assert(BoardKeys_DecodeGpioB(all_high) == 0U);
    uint32_t key1_and_key6 = all_high & ~((1UL << 0) | (1UL << 12));
    assert(BoardKeys_DecodeGpioB(key1_and_key6) == ((1U << 0) | (1U << 5)));
    uint32_t spare_pb21 = all_high & ~(1UL << 21);
    assert(BoardKeys_DecodeGpioB(spare_pb21) == (1U << BOARD_KEY_SPARE));

    BoardKeys keys;
    BoardKeysPort port = {.read_raw_mask = mock_read, .ctx = NULL};
    g_mock_mask = 0U;
    BoardKeys_Init(&keys, &port, 0U);

    /* Bounce < 20 ms must be ignored */
    g_mock_mask = (1U << BOARD_KEY_1);
    BoardKeys_Update(&keys, 10U);
    g_mock_mask = 0U;
    BoardKeys_Update(&keys, 20U);
    BoardKeyEvent evt;
    assert(!BoardKeys_PopEvent(&keys, &evt));

    /* Short press: hold 50 ms then release for 25 ms */
    g_mock_mask = (1U << BOARD_KEY_2);
    BoardKeys_Update(&keys, 100U);
    BoardKeys_Update(&keys, 125U);
    assert(BoardKeys_IsPressed(&keys, BOARD_KEY_2));
    g_mock_mask = 0U;
    BoardKeys_Update(&keys, 150U);
    BoardKeys_Update(&keys, 175U);
    assert(!BoardKeys_IsPressed(&keys, BOARD_KEY_2));
    assert(BoardKeys_PopEvent(&keys, &evt));
    assert(evt.id == BOARD_KEY_2 && evt.type == BOARD_KEY_EVENT_SHORT_PRESS);
    assert(BoardKeys_PopEvent(&keys, &evt));
    assert(evt.id == BOARD_KEY_2 && evt.type == BOARD_KEY_EVENT_RELEASE);
    assert(!BoardKeys_PopEvent(&keys, &evt));

    /* Long press: hold >= 800 ms, then release (should NOT emit short press) */
    g_mock_mask = (1U << BOARD_KEY_4);
    BoardKeys_Update(&keys, 200U);
    BoardKeys_Update(&keys, 225U);
    BoardKeys_Update(&keys, 1030U);
    assert(BoardKeys_PopEvent(&keys, &evt));
    assert(evt.id == BOARD_KEY_4 && evt.type == BOARD_KEY_EVENT_LONG_PRESS);
    g_mock_mask = 0U;
    BoardKeys_Update(&keys, 1050U);
    BoardKeys_Update(&keys, 1075U);
    assert(BoardKeys_PopEvent(&keys, &evt));
    assert(evt.id == BOARD_KEY_4 && evt.type == BOARD_KEY_EVENT_RELEASE);
    assert(!BoardKeys_PopEvent(&keys, &evt));

    printf("test_board_keys PASS\n");
    return 0;
}
