#ifndef VISION_UART_H
#define VISION_UART_H

#include <stdbool.h>
#include <stdint.h>

#define VISION_FRAME_HEAD0 0xAAU
#define VISION_FRAME_HEAD1 0x55U
#define VISION_FRAME_LEN 8U
#define VISION_DEFAULT_TIMEOUT_US 200000U
#define VISION_RX_RING_SIZE 64U

typedef struct {
    int16_t ball_pos_01mm;
    bool valid;
    bool fresh;
    uint32_t last_frame_us;
    uint32_t frame_count;
    uint32_t checksum_errors;
    uint32_t rx_hw_errors;
    uint32_t rx_overflows;
} VisionBallState;

typedef struct {
    uint8_t state;
    uint8_t buf[VISION_FRAME_LEN];
    uint32_t timeout_us;
    int16_t ball_pos_01mm;
    bool valid;
    bool have_frame;
    uint32_t last_frame_us;
    uint32_t frame_count;
    uint32_t checksum_errors;
    uint32_t rx_hw_errors;
    uint32_t rx_overflows;
} VisionUart;

void Vision_Init(VisionUart *vis, uint32_t timeout_us);
bool Vision_FeedByte(VisionUart *vis, uint8_t byte, uint32_t now_us);
void Vision_GetBallState(const VisionUart *vis, uint32_t now_us, VisionBallState *out_state);

#ifndef VISION_UART_HOST_TEST
void Vision_Mspm0Init(void);
void Vision_Mspm0Poll(VisionUart *vis, uint32_t now_us);
#endif

#endif
