#include "vision_uart.h"
#include <assert.h>
#include <stdio.h>

static void feed_frame(VisionUart *vis, int16_t pos_01mm, uint8_t valid, uint8_t bad_sum, uint32_t now_us)
{
    uint16_t u = (uint16_t)pos_01mm;
    uint8_t lo = (uint8_t)(u & 0xFFU);
    uint8_t hi = (uint8_t)((u >> 8U) & 0xFFU);
    uint8_t sum = (uint8_t)(lo + hi + valid + bad_sum);
    const uint8_t frame[8] = {0xAAU, 0x55U, lo, hi, valid, 0x00U, 0x00U, sum};
    for (unsigned i = 0U; i < 8U; ++i) {
        (void)Vision_FeedByte(vis, frame[i], now_us);
    }
}

int main(void)
{
    VisionUart vis;
    VisionBallState st;
    Vision_Init(&vis, 200000U);

    /* Garbage bytes before header must resync cleanly */
    assert(!Vision_FeedByte(&vis, 0x12U, 1000U));
    assert(!Vision_FeedByte(&vis, 0xAAU, 1000U));
    assert(!Vision_FeedByte(&vis, 0xAAU, 1000U));
    assert(!Vision_FeedByte(&vis, 0x55U, 1000U));
    assert(!Vision_FeedByte(&vis, 0xCEU, 1000U)); /* -50 = 0xFFCE (-5.0 mm) */
    assert(!Vision_FeedByte(&vis, 0xFFU, 1000U));
    assert(!Vision_FeedByte(&vis, 0x01U, 1000U));
    assert(!Vision_FeedByte(&vis, 0x00U, 1000U));
    assert(!Vision_FeedByte(&vis, 0x00U, 1000U));
    assert(Vision_FeedByte(&vis, (uint8_t)(0xCEU + 0xFFU + 0x01U), 1000U));

    Vision_GetBallState(&vis, 50000U, &st);
    assert(st.fresh && st.valid && st.ball_pos_01mm == -50);
    assert(st.frame_count == 1U && st.checksum_errors == 0U);

    /* Bad checksum increments error counter and keeps previous valid data */
    feed_frame(&vis, 120, 1U, 1U, 60000U);
    Vision_GetBallState(&vis, 65000U, &st);
    assert(st.checksum_errors == 1U && st.ball_pos_01mm == -50);

    /* Timeout invalidates fresh/valid */
    Vision_GetBallState(&vis, 250000U, &st);
    assert(!st.fresh && !st.valid);

    printf("test_vision_uart PASS\n");
    return 0;
}
