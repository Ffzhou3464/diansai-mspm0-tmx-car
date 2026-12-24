#ifndef OLED_SSD1306_H
#define OLED_SSD1306_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define OLED_WIDTH 128U
#define OLED_PAGES 8U
#define OLED_CHUNK_BYTES 32U
#define OLED_CHUNKS_PER_PAGE (OLED_WIDTH / OLED_CHUNK_BYTES)
#define OLED_STEPS_PER_PAGE (1U + OLED_CHUNKS_PER_PAGE) /* 1 page-addr step + 4 data chunks */
#define OLED_ADDR_7BIT 0x3CU
#define OLED_CHUNK_PERIOD_US 2500U /* 8 pages * 5 steps * 2.5 ms = 100 ms (10 Hz) */
#define OLED_RETRY_US 1000000U

typedef struct {
    bool (*i2c_write)(void *ctx, uint8_t addr7, const uint8_t *data, size_t len);
    void *ctx;
} OledPort;

typedef struct {
    uint8_t task_id;
    uint8_t state;
    uint32_t elapsed_ms;
    int16_t speed_rpm;
    int32_t dist_mm;
    int16_t ball_target_mm;
    int16_t ball_meas_mm;
    bool ball_valid;
} OledH26Status;

typedef struct {
    OledPort port;
    uint8_t fb[OLED_PAGES][OLED_WIDTH];
    uint8_t page_dirty;
    uint8_t current_page;
    uint8_t current_chunk;
    bool present;
    bool initialized;
    bool has_rendered;
    char last_line0[22];
    char last_line3[22];
    uint32_t last_page_us;
    uint32_t last_retry_us;
    uint32_t error_count;
} OledState;

void Oled_Init(OledState *oled, const OledPort *port, uint32_t now_us);
void Oled_Clear(OledState *oled);
void Oled_DrawText(OledState *oled, uint8_t col_char, uint8_t page, const char *text);
void Oled_RenderH26Status(OledState *oled, const OledH26Status *status);
void Oled_Poll(OledState *oled, uint32_t now_us);

#ifndef OLED_SSD1306_HOST_TEST
OledPort Oled_Mspm0Port(void);
#endif

#endif
