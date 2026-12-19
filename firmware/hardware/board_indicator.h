#ifndef BOARD_INDICATOR_H
#define BOARD_INDICATOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    IND_BEEP_OFF = 0,
    IND_BEEP_SHORT = 1,
    IND_BEEP_DOUBLE = 2,
    IND_BEEP_LONG_ALARM = 3,
} IndBeepPattern;

typedef enum {
    IND_LED_OFF = 0,
    IND_LED_ON = 1,
    IND_LED_BLINK_SLOW = 2,
    IND_LED_BLINK_FAST = 3,
} IndLedPattern;

typedef struct {
    void (*set_buzzer)(void *ctx, bool on);
    void (*set_led)(void *ctx, bool on);
    void *ctx;
} BoardIndicatorPort;

typedef struct {
    BoardIndicatorPort port;
    IndBeepPattern beep_pattern;
    uint8_t beep_step;
    uint32_t beep_step_ms;
    bool buzzer_on;
    IndLedPattern led_pattern;
    uint32_t led_toggle_ms;
    bool led_on;
    bool initialized;
} BoardIndicator;

void BoardIndicator_Init(BoardIndicator *ind, const BoardIndicatorPort *port, uint32_t now_ms);
void BoardIndicator_SetBeep(BoardIndicator *ind, IndBeepPattern pattern, uint32_t now_ms);
void BoardIndicator_SetLed(BoardIndicator *ind, IndLedPattern pattern, uint32_t now_ms);
void BoardIndicator_Update(BoardIndicator *ind, uint32_t now_ms);

#ifndef BOARD_INDICATOR_HOST_TEST
BoardIndicatorPort BoardIndicator_Mspm0Port(void);
#endif

#endif
