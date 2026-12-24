#include "oled_ssd1306.h"
#include <stdio.h>
#include <string.h>

#ifndef OLED_SSD1306_HOST_TEST
#include "ti_msp_dl_config.h"
#endif

static const uint8_t k_font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */
    {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
    {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */
    {0x00,0x05,0x03,0x00,0x00}, /* '\'' */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */
    {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* '*' */
    {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
    {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */
    {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<' */
    {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */
    {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
    {0x00,0x7F,0x41,0x41,0x00}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* '\\' */
    {0x00,0x41,0x41,0x7F,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^' */
    {0x40,0x40,0x40,0x40,0x40}, /* '_' */
    {0x00,0x01,0x02,0x04,0x00}, /* '`' */
    {0x20,0x54,0x54,0x54,0x78}, /* 'a' */
    {0x7F,0x48,0x44,0x44,0x38}, /* 'b' */
    {0x38,0x44,0x44,0x44,0x20}, /* 'c' */
    {0x38,0x44,0x44,0x48,0x7F}, /* 'd' */
    {0x38,0x54,0x54,0x54,0x18}, /* 'e' */
    {0x08,0x7E,0x09,0x01,0x02}, /* 'f' */
    {0x0C,0x52,0x52,0x52,0x3E}, /* 'g' */
    {0x7F,0x08,0x04,0x04,0x78}, /* 'h' */
    {0x00,0x44,0x7D,0x40,0x00}, /* 'i' */
    {0x20,0x40,0x44,0x3D,0x00}, /* 'j' */
    {0x7F,0x10,0x28,0x44,0x00}, /* 'k' */
    {0x00,0x41,0x7F,0x40,0x00}, /* 'l' */
    {0x7C,0x04,0x18,0x04,0x78}, /* 'm' */
    {0x7C,0x08,0x04,0x04,0x78}, /* 'n' */
    {0x38,0x44,0x44,0x44,0x38}, /* 'o' */
    {0x7C,0x14,0x14,0x14,0x08}, /* 'p' */
    {0x08,0x14,0x14,0x18,0x7C}, /* 'q' */
    {0x7C,0x08,0x04,0x04,0x08}, /* 'r' */
    {0x48,0x54,0x54,0x54,0x20}, /* 's' */
    {0x04,0x3F,0x44,0x40,0x20}, /* 't' */
    {0x3C,0x40,0x40,0x20,0x7C}, /* 'u' */
    {0x1C,0x20,0x40,0x20,0x1C}, /* 'v' */
    {0x3C,0x40,0x30,0x40,0x3C}, /* 'w' */
    {0x44,0x28,0x10,0x28,0x44}, /* 'x' */
    {0x0C,0x50,0x50,0x50,0x3C}, /* 'y' */
    {0x44,0x64,0x54,0x4C,0x44}, /* 'z' */
};

static bool write_cmd(OledState *oled, uint8_t cmd)
{
    if (!oled || !oled->port.i2c_write) return false;
    const uint8_t buf[2] = {0x00U, cmd};
    return oled->port.i2c_write(oled->port.ctx, OLED_ADDR_7BIT, buf, sizeof buf);
}

static bool send_init_sequence(OledState *oled)
{
    static const uint8_t init_cmds[] = {
        0xAEU, 0x20U, 0x02U, 0xB0U, 0xC8U, 0x00U, 0x10U, 0x40U,
        0x81U, 0xCFU, 0xA1U, 0xA6U, 0xA8U, 0x3FU, 0xA4U, 0xD3U,
        0x00U, 0xD5U, 0x80U, 0xD9U, 0xF1U, 0xDAU, 0x12U, 0xDBU,
        0x40U, 0x8DU, 0x14U, 0xAFU,
    };
    for (size_t i = 0U; i < sizeof init_cmds; ++i) {
        if (!write_cmd(oled, init_cmds[i])) {
            ++oled->error_count;
            return false;
        }
    }
    return true;
}

void Oled_Init(OledState *oled, const OledPort *port, uint32_t now_us)
{
    if (!oled || !port) return;
    memset(oled, 0, sizeof *oled);
    oled->port = *port;
    oled->last_page_us = now_us;
    oled->last_retry_us = now_us;
    oled->page_dirty = 0xFFU;
    oled->present = send_init_sequence(oled);
    oled->initialized = true;
}

void Oled_Clear(OledState *oled)
{
    if (!oled) return;
    memset(oled->fb, 0, sizeof oled->fb);
    oled->page_dirty = 0xFFU;
}

void Oled_DrawText(OledState *oled, uint8_t col_char, uint8_t page, const char *text)
{
    if (!oled || !text || page >= OLED_PAGES) return;
    uint16_t x = (uint16_t)col_char * 6U;
    for (size_t i = 0U; text[i] != '\0' && x + 5U < OLED_WIDTH; ++i) {
        unsigned char ch = (unsigned char)text[i];
        uint8_t idx = (ch >= 0x20U && ch <= 0x7AU) ? (uint8_t)(ch - 0x20U) : 0U;
        for (uint8_t c = 0U; c < 5U; ++c) {
            oled->fb[page][x + c] = k_font5x7[idx][c];
        }
        oled->fb[page][x + 5U] = 0x00U;
        x += 6U;
    }
    oled->page_dirty |= (uint8_t)(1U << page);
}

void Oled_RenderH26Status(OledState *oled, const OledH26Status *status)
{
    if (!oled || !status) return;
    static const char *const k_state_names[] = {"IDLE", "RUN", "DONE", "FAIL", "ABRT"};
    static const char *const k_mode_names[] = {"IDLE", "MOVE", "TURN", "TRK", "SEQ"};
    const char *label = (status->task_id < (sizeof k_mode_names / sizeof k_mode_names[0]))
        ? k_mode_names[status->task_id]
        : "IDLE";
    const char *state_str = (status->state < (sizeof k_state_names / sizeof k_state_names[0]))
        ? k_state_names[status->state]
        : "IDLE";
    char line0[22];
    char line3[22];
    if (status->state == 1U) {
        snprintf(line0, sizeof line0, "%s RUN", label);
    } else if (status->task_id == 0U && status->state == 0U) {
        snprintf(line0, sizeof line0, "IDLE");
    } else {
        snprintf(line0, sizeof line0, "%s %s", label, state_str);
    }
    snprintf(line3, sizeof line3, "TIME: %lu.%01lu s",
             (unsigned long)(status->elapsed_ms / 1000U),
             (unsigned long)((status->elapsed_ms % 1000U) / 100U));
    if (oled->has_rendered &&
        strcmp(oled->last_line0, line0) == 0 &&
        strcmp(oled->last_line3, line3) == 0) {
        return;
    }
    const bool first = !oled->has_rendered;
    memcpy(oled->last_line0, line0, sizeof line0);
    memcpy(oled->last_line3, line3, sizeof line3);
    oled->has_rendered = true;
    if (first) {
        Oled_Clear(oled);
    } else {
        memset(oled->fb[0], 0, OLED_WIDTH);
        memset(oled->fb[3], 0, OLED_WIDTH);
        oled->page_dirty |= (uint8_t)((1U << 0) | (1U << 3));
    }
    Oled_DrawText(oled, 0U, 0U, line0);
    Oled_DrawText(oled, 0U, 3U, line3);
}

void Oled_Poll(OledState *oled, uint32_t now_us)
{
    if (!oled || !oled->initialized || !oled->port.i2c_write) return;
    if (!oled->present) {
        if ((uint32_t)(now_us - oled->last_retry_us) < OLED_RETRY_US) return;
        oled->last_retry_us = now_us;
        oled->present = send_init_sequence(oled);
        if (oled->present) {
            oled->page_dirty = 0xFFU;
            oled->current_chunk = 0U;
        }
        return;
    }
    if ((uint32_t)(now_us - oled->last_page_us) < OLED_CHUNK_PERIOD_US) return;
    oled->last_page_us = now_us;

    uint8_t page = oled->current_page;
    if ((oled->page_dirty & (uint8_t)(1U << page)) == 0U) {
        oled->current_chunk = 0U;
        oled->current_page = (uint8_t)((oled->current_page + 1U) % OLED_PAGES);
        return;
    }

    uint8_t step = oled->current_chunk;
    if (step == 0U) {
        /* Batch page+column address setup into one 4-byte I2C write (~0.11 ms @ 400 kHz). */
        const uint8_t addr_pkt[4] = {0x00U, (uint8_t)(0xB0U | page), 0x00U, 0x10U};
        if (!oled->port.i2c_write(oled->port.ctx, OLED_ADDR_7BIT, addr_pkt, sizeof addr_pkt)) {
            oled->present = false;
            oled->current_chunk = 0U;
            oled->last_retry_us = now_us;
            ++oled->error_count;
            return;
        }
        oled->current_chunk = 1U;
        return;
    }

    uint8_t chunk = (uint8_t)(step - 1U);
    uint8_t pkt[1U + OLED_CHUNK_BYTES];
    pkt[0] = 0x40U;
    memcpy(&pkt[1], &oled->fb[page][chunk * OLED_CHUNK_BYTES], OLED_CHUNK_BYTES);
    if (!oled->port.i2c_write(oled->port.ctx, OLED_ADDR_7BIT, pkt, sizeof pkt)) {
        oled->present = false;
        oled->current_chunk = 0U;
        oled->last_retry_us = now_us;
        ++oled->error_count;
        return;
    }

    ++oled->current_chunk;
    if (oled->current_chunk >= OLED_STEPS_PER_PAGE) {
        oled->current_chunk = 0U;
        oled->page_dirty &= (uint8_t)~(1U << page);
        oled->current_page = (uint8_t)((oled->current_page + 1U) % OLED_PAGES);
    }
}

#ifndef OLED_SSD1306_HOST_TEST
static bool wait_i2c_ready(void)
{
    /* Only require bus idle before starting a new transfer; sticky ERROR from a
     * prior NACK is cleared by hardware when startControllerTransfer runs. */
    for (uint32_t spin = 0U; spin < 40000U; ++spin) {
        uint32_t st = DL_I2C_getControllerStatus(I2C0);
        if ((st & DL_I2C_CONTROLLER_STATUS_BUSY_BUS) == 0U &&
            (st & DL_I2C_CONTROLLER_STATUS_IDLE) != 0U) {
            return true;
        }
    }
    return false;
}

static bool wait_i2c_done(void)
{
    for (uint32_t spin = 0U; spin < 40000U; ++spin) {
        uint32_t st = DL_I2C_getControllerStatus(I2C0);
        if ((st & DL_I2C_CONTROLLER_STATUS_BUSY) == 0U &&
            (st & DL_I2C_CONTROLLER_STATUS_IDLE) != 0U) {
            return (st & DL_I2C_CONTROLLER_STATUS_ERROR) == 0U;
        }
    }
    return false;
}

static bool mspm0_i2c0_write(void *ctx, uint8_t addr7, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (!data || len == 0U) return false;
    if (!wait_i2c_ready()) {
        DL_I2C_flushControllerTXFIFO(I2C0);
        return false;
    }
    DL_I2C_flushControllerTXFIFO(I2C0);
    size_t sent = DL_I2C_fillControllerTXFIFO(I2C0, (uint8_t *)data, (uint16_t)len);
    DL_I2C_startControllerTransfer(I2C0, addr7, DL_I2C_CONTROLLER_DIRECTION_TX, (uint16_t)len);
    /* Errata I2C_ERR_13: wait >= 3 I2C functional clock cycles before polling BUSY/IDLE. */
    delay_cycles(16U);
    while (sent < len) {
        uint32_t spin = 20000U;
        while (DL_I2C_isControllerTXFIFOFull(I2C0)) {
            if ((DL_I2C_getControllerStatus(I2C0) & DL_I2C_CONTROLLER_STATUS_ERROR) != 0U ||
                --spin == 0U) {
                DL_I2C_flushControllerTXFIFO(I2C0);
                return false;
            }
        }
        sent += DL_I2C_fillControllerTXFIFO(I2C0, (uint8_t *)&data[sent], (uint16_t)(len - sent));
    }
    if (!wait_i2c_done()) {
        DL_I2C_flushControllerTXFIFO(I2C0);
        return false;
    }
    return true;
}

OledPort Oled_Mspm0Port(void)
{
    DL_GPIO_enablePower(GPIOA);
    DL_I2C_reset(I2C0);
    DL_I2C_enablePower(I2C0);
    delay_cycles(16U);
    DL_GPIO_initPeripheralInputFunctionFeatures(IOMUX_PINCM1, IOMUX_PINCM1_PF_I2C0_SDA,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initPeripheralInputFunctionFeatures(IOMUX_PINCM2, IOMUX_PINCM2_PF_I2C0_SCL,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_enableHiZ(IOMUX_PINCM1);
    DL_GPIO_enableHiZ(IOMUX_PINCM2);
    const DL_I2C_ClockConfig clk = {
        .clockSel = DL_I2C_CLOCK_BUSCLK,
        .divideRatio = DL_I2C_CLOCK_DIVIDE_1,
    };
    DL_I2C_setClockConfig(I2C0, &clk);
    /* 40 MHz ULPCLK / (10 * (9 + 1)) = 400 kHz */
    DL_I2C_setTimerPeriod(I2C0, 9U);
    DL_I2C_enableController(I2C0);
    return (OledPort){.i2c_write = mspm0_i2c0_write, .ctx = NULL};
}
#endif
