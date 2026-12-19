#include "board_keys.h"
#include <string.h>

#ifndef BOARD_KEYS_HOST_TEST
#include "ti_msp_dl_config.h"
#endif

static const uint32_t k_gpiob_pins[BOARD_KEY_COUNT] = {
    (1UL << 0),  /* PB0  KEY1 */
    (1UL << 1),  /* PB1  KEY2 */
    (1UL << 4),  /* PB4  KEY3 */
    (1UL << 10), /* PB10 KEY4 */
    (1UL << 11), /* PB11 KEY5 */
    (1UL << 12), /* PB12 KEY6 */
    (1UL << 21), /* PB21 SPARE */
};

uint8_t BoardKeys_DecodeGpioB(uint32_t gpiob_din)
{
    uint8_t mask = 0U;
    for (uint8_t i = 0U; i < BOARD_KEY_COUNT; ++i) {
        if ((gpiob_din & k_gpiob_pins[i]) == 0U) {
            mask |= (uint8_t)(1U << i);
        }
    }
    return mask;
}

static void push_event(BoardKeys *keys, BoardKeyId id, BoardKeyEventType type)
{
    uint8_t next = (uint8_t)((keys->q_head + 1U) % BOARD_KEYS_EVENT_QUEUE_CAP);
    if (next == keys->q_tail) {
        return;
    }
    keys->queue[keys->q_head] = (BoardKeyEvent){.id = id, .type = type};
    keys->q_head = next;
}

void BoardKeys_Init(BoardKeys *keys, const BoardKeysPort *port, uint32_t now_ms)
{
    if (!keys || !port || !port->read_raw_mask) return;
    memset(keys, 0, sizeof *keys);
    keys->port = *port;
    uint8_t raw = (uint8_t)(keys->port.read_raw_mask(keys->port.ctx) & ((1U << BOARD_KEY_COUNT) - 1U));
    keys->stable_mask = raw;
    keys->last_raw_mask = raw;
    for (uint8_t i = 0U; i < BOARD_KEY_COUNT; ++i) {
        keys->debounce_start_ms[i] = now_ms;
        keys->press_start_ms[i] = now_ms;
    }
    keys->initialized = true;
}

void BoardKeys_Update(BoardKeys *keys, uint32_t now_ms)
{
    if (!keys || !keys->initialized || !keys->port.read_raw_mask) return;
    uint8_t raw = (uint8_t)(keys->port.read_raw_mask(keys->port.ctx) & ((1U << BOARD_KEY_COUNT) - 1U));
    for (uint8_t i = 0U; i < BOARD_KEY_COUNT; ++i) {
        uint8_t bit = (uint8_t)(1U << i);
        uint8_t raw_bit = (uint8_t)(raw & bit);
        uint8_t last_bit = (uint8_t)(keys->last_raw_mask & bit);
        if (raw_bit != last_bit) {
            keys->last_raw_mask = (uint8_t)((keys->last_raw_mask & ~bit) | raw_bit);
            keys->debounce_start_ms[i] = now_ms;
        } else if ((uint32_t)(now_ms - keys->debounce_start_ms[i]) >= BOARD_KEYS_DEBOUNCE_MS) {
            uint8_t stable_bit = (uint8_t)(keys->stable_mask & bit);
            if (raw_bit != stable_bit) {
                keys->stable_mask = (uint8_t)((keys->stable_mask & ~bit) | raw_bit);
                if (raw_bit != 0U) {
                    keys->press_start_ms[i] = now_ms;
                    keys->long_fired_mask &= (uint8_t)~bit;
                } else {
                    if ((keys->long_fired_mask & bit) == 0U) {
                        push_event(keys, (BoardKeyId)i, BOARD_KEY_EVENT_SHORT_PRESS);
                    }
                    push_event(keys, (BoardKeyId)i, BOARD_KEY_EVENT_RELEASE);
                }
            } else if (stable_bit != 0U && (keys->long_fired_mask & bit) == 0U) {
                if ((uint32_t)(now_ms - keys->press_start_ms[i]) >= BOARD_KEYS_LONG_PRESS_MS) {
                    keys->long_fired_mask |= bit;
                    push_event(keys, (BoardKeyId)i, BOARD_KEY_EVENT_LONG_PRESS);
                }
            }
        }
    }
}

bool BoardKeys_PopEvent(BoardKeys *keys, BoardKeyEvent *out_event)
{
    if (!keys || !out_event || keys->q_head == keys->q_tail) return false;
    *out_event = keys->queue[keys->q_tail];
    keys->q_tail = (uint8_t)((keys->q_tail + 1U) % BOARD_KEYS_EVENT_QUEUE_CAP);
    return true;
}

bool BoardKeys_IsPressed(const BoardKeys *keys, BoardKeyId id)
{
    if (!keys || (unsigned)id >= BOARD_KEY_COUNT) return false;
    return (keys->stable_mask & (uint8_t)(1U << (unsigned)id)) != 0U;
}

#ifndef BOARD_KEYS_HOST_TEST
#define BOARD_KEYS_GPIOB_MASK                                                  \
    (DL_GPIO_PIN_0 | DL_GPIO_PIN_1 | DL_GPIO_PIN_4 | DL_GPIO_PIN_10 |         \
     DL_GPIO_PIN_11 | DL_GPIO_PIN_12 | DL_GPIO_PIN_21)

static uint8_t mspm0_read_keys(void *ctx)
{
    (void)ctx;
    return BoardKeys_DecodeGpioB(DL_GPIO_readPins(GPIOB, BOARD_KEYS_GPIOB_MASK));
}

BoardKeysPort BoardKeys_Mspm0Port(void)
{
    static const uint32_t iomuxes[BOARD_KEY_COUNT] = {
        IOMUX_PINCM12, IOMUX_PINCM13, IOMUX_PINCM17, IOMUX_PINCM27,
        IOMUX_PINCM28, IOMUX_PINCM29, IOMUX_PINCM49,
    };
    DL_GPIO_enablePower(GPIOB);
    DL_GPIO_disableOutput(GPIOB, BOARD_KEYS_GPIOB_MASK);
    for (unsigned i = 0U; i < BOARD_KEY_COUNT; ++i) {
        DL_GPIO_initDigitalInputFeatures(iomuxes[i], DL_GPIO_INVERSION_DISABLE,
            DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    }
    return (BoardKeysPort){.read_raw_mask = mspm0_read_keys, .ctx = NULL};
}
#endif
