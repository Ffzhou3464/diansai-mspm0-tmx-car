#ifndef BOARD_KEYS_H
#define BOARD_KEYS_H

#include <stdbool.h>
#include <stdint.h>

#define BOARD_KEY_COUNT 7U
#define BOARD_KEYS_DEBOUNCE_MS 20U
#define BOARD_KEYS_LONG_PRESS_MS 800U
#define BOARD_KEYS_EVENT_QUEUE_CAP 16U

typedef enum {
    BOARD_KEY_1 = 0,     /* PB0 */
    BOARD_KEY_2 = 1,     /* PB1 */
    BOARD_KEY_3 = 2,     /* PB4 */
    BOARD_KEY_4 = 3,     /* PB10 */
    BOARD_KEY_5 = 4,     /* PB11 */
    BOARD_KEY_6 = 5,     /* PB12 */
    BOARD_KEY_SPARE = 6, /* PB21 onboard spare */
} BoardKeyId;

typedef enum {
    BOARD_KEY_EVENT_NONE = 0,
    BOARD_KEY_EVENT_SHORT_PRESS = 1,
    BOARD_KEY_EVENT_LONG_PRESS = 2,
    BOARD_KEY_EVENT_RELEASE = 3,
} BoardKeyEventType;

typedef struct {
    BoardKeyId id;
    BoardKeyEventType type;
} BoardKeyEvent;

typedef struct {
    uint8_t (*read_raw_mask)(void *ctx); /* bit i = 1 means pressed */
    void *ctx;
} BoardKeysPort;

typedef struct {
    BoardKeysPort port;
    uint8_t stable_mask;
    uint8_t last_raw_mask;
    uint8_t long_fired_mask;
    uint32_t debounce_start_ms[BOARD_KEY_COUNT];
    uint32_t press_start_ms[BOARD_KEY_COUNT];
    BoardKeyEvent queue[BOARD_KEYS_EVENT_QUEUE_CAP];
    uint8_t q_head;
    uint8_t q_tail;
    bool initialized;
} BoardKeys;

void BoardKeys_Init(BoardKeys *keys, const BoardKeysPort *port, uint32_t now_ms);
void BoardKeys_Update(BoardKeys *keys, uint32_t now_ms);
bool BoardKeys_PopEvent(BoardKeys *keys, BoardKeyEvent *out_event);
bool BoardKeys_IsPressed(const BoardKeys *keys, BoardKeyId id);
uint8_t BoardKeys_DecodeGpioB(uint32_t gpiob_din);

#ifndef BOARD_KEYS_HOST_TEST
BoardKeysPort BoardKeys_Mspm0Port(void);
#endif

#endif
