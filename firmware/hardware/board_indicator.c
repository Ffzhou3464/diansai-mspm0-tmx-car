#include "board_indicator.h"
#include <string.h>

#ifndef BOARD_INDICATOR_HOST_TEST
#include "ti_msp_dl_config.h"
#endif

static void apply_buzzer(BoardIndicator *ind, bool on)
{
    if (ind->buzzer_on == on && ind->initialized) return;
    ind->buzzer_on = on;
    if (ind->port.set_buzzer) ind->port.set_buzzer(ind->port.ctx, on);
}

static void apply_led(BoardIndicator *ind, bool on)
{
    if (ind->led_on == on && ind->initialized) return;
    ind->led_on = on;
    if (ind->port.set_led) ind->port.set_led(ind->port.ctx, on);
}

void BoardIndicator_Init(BoardIndicator *ind, const BoardIndicatorPort *port, uint32_t now_ms)
{
    if (!ind || !port) return;
    memset(ind, 0, sizeof *ind);
    ind->port = *port;
    ind->beep_step_ms = now_ms;
    ind->led_toggle_ms = now_ms;
    apply_buzzer(ind, false);
    apply_led(ind, false);
    ind->initialized = true;
}

void BoardIndicator_SetBeep(BoardIndicator *ind, IndBeepPattern pattern, uint32_t now_ms)
{
    if (!ind || !ind->initialized) return;
    ind->beep_pattern = pattern;
    ind->beep_step = 0U;
    ind->beep_step_ms = now_ms;
    apply_buzzer(ind, pattern != IND_BEEP_OFF);
}

void BoardIndicator_SetLed(BoardIndicator *ind, IndLedPattern pattern, uint32_t now_ms)
{
    if (!ind || !ind->initialized) return;
    ind->led_pattern = pattern;
    ind->led_toggle_ms = now_ms;
    apply_led(ind, pattern == IND_LED_ON || pattern == IND_LED_BLINK_SLOW ||
                        pattern == IND_LED_BLINK_FAST);
}

void BoardIndicator_Update(BoardIndicator *ind, uint32_t now_ms)
{
    if (!ind || !ind->initialized) return;
    uint32_t b_elapsed = (uint32_t)(now_ms - ind->beep_step_ms);
    switch (ind->beep_pattern) {
    case IND_BEEP_OFF:
        apply_buzzer(ind, false);
        break;
    case IND_BEEP_SHORT:
        if (b_elapsed >= 80U) {
            ind->beep_pattern = IND_BEEP_OFF;
            apply_buzzer(ind, false);
        }
        break;
    case IND_BEEP_DOUBLE:
        if (b_elapsed >= 80U) {
            ind->beep_step_ms = now_ms;
            ++ind->beep_step;
            if (ind->beep_step == 1U) {
                apply_buzzer(ind, false);
            } else if (ind->beep_step == 2U) {
                apply_buzzer(ind, true);
            } else {
                ind->beep_pattern = IND_BEEP_OFF;
                apply_buzzer(ind, false);
            }
        }
        break;
    case IND_BEEP_LONG_ALARM:
        if (b_elapsed >= 400U) {
            ind->beep_step_ms = now_ms;
            apply_buzzer(ind, !ind->buzzer_on);
        }
        break;
    }

    uint32_t l_elapsed = (uint32_t)(now_ms - ind->led_toggle_ms);
    if (ind->led_pattern == IND_LED_BLINK_SLOW && l_elapsed >= 500U) {
        ind->led_toggle_ms = now_ms;
        apply_led(ind, !ind->led_on);
    } else if (ind->led_pattern == IND_LED_BLINK_FAST && l_elapsed >= 150U) {
        ind->led_toggle_ms = now_ms;
        apply_led(ind, !ind->led_on);
    }
}

#ifndef BOARD_INDICATOR_HOST_TEST
static void mspm0_set_buzzer(void *ctx, bool on)
{
    (void)ctx;
    if (on) DL_GPIO_setPins(GPIOA, DL_GPIO_PIN_24);
    else DL_GPIO_clearPins(GPIOA, DL_GPIO_PIN_24);
}

static void mspm0_set_led(void *ctx, bool on)
{
    (void)ctx;
    /* Tianmengxing onboard PB22 LED is active-low (low = ON, high = OFF). */
    if (on) DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_22);
    else DL_GPIO_setPins(GPIOB, DL_GPIO_PIN_22);
}

BoardIndicatorPort BoardIndicator_Mspm0Port(void)
{
    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);
    DL_GPIO_clearPins(GPIOA, DL_GPIO_PIN_24);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM54);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_24);
    DL_GPIO_setPins(GPIOB, DL_GPIO_PIN_22);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM50);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_22);
    return (BoardIndicatorPort){
        .set_buzzer = mspm0_set_buzzer,
        .set_led = mspm0_set_led,
        .ctx = NULL,
    };
}
#endif
