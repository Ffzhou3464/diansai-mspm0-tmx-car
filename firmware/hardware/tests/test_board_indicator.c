#include "board_indicator.h"
#include <assert.h>
#include <stdio.h>

static bool g_buzzer;
static bool g_led;

static void mock_buzzer(void *ctx, bool on)
{
    (void)ctx;
    g_buzzer = on;
}

static void mock_led(void *ctx, bool on)
{
    (void)ctx;
    g_led = on;
}

int main(void)
{
    BoardIndicator ind;
    BoardIndicatorPort port = {.set_buzzer = mock_buzzer, .set_led = mock_led, .ctx = NULL};
    BoardIndicator_Init(&ind, &port, 0U);
    assert(!g_buzzer && !g_led);

    /* Short beep turns off after 80 ms */
    BoardIndicator_SetBeep(&ind, IND_BEEP_SHORT, 100U);
    assert(g_buzzer);
    BoardIndicator_Update(&ind, 150U);
    assert(g_buzzer);
    BoardIndicator_Update(&ind, 180U);
    assert(!g_buzzer);

    /* Double beep: ON(0..80), OFF(80..160), ON(160..240), OFF */
    BoardIndicator_SetBeep(&ind, IND_BEEP_DOUBLE, 200U);
    assert(g_buzzer);
    BoardIndicator_Update(&ind, 280U);
    assert(!g_buzzer);
    BoardIndicator_Update(&ind, 360U);
    assert(g_buzzer);
    BoardIndicator_Update(&ind, 440U);
    assert(!g_buzzer);

    /* LED fast blink toggles every 150 ms */
    BoardIndicator_SetLed(&ind, IND_LED_BLINK_FAST, 500U);
    assert(g_led);
    BoardIndicator_Update(&ind, 650U);
    assert(!g_led);
    BoardIndicator_Update(&ind, 800U);
    assert(g_led);

    printf("test_board_indicator PASS\n");
    return 0;
}
