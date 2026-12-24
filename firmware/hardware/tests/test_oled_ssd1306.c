#ifdef OLED_SSD1306_HOST_TEST
#include "oled_ssd1306.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static bool g_i2c_ok = true;
static unsigned g_i2c_writes;
static unsigned g_data_chunks;
static size_t g_max_write_len;
static uint8_t g_last_addr;

static bool mock_i2c_write(void *ctx, uint8_t addr7, const uint8_t *data, size_t len)
{
    (void)ctx;
    g_last_addr = addr7;
    if (!g_i2c_ok || !data || len == 0U) return false;
    ++g_i2c_writes;
    if (len > g_max_write_len) g_max_write_len = len;
    if (data[0] == 0x40U && len == (1U + OLED_CHUNK_BYTES)) {
        ++g_data_chunks;
    }
    return true;
}

int main(void)
{
    OledState oled;
    OledPort port = {.i2c_write = mock_i2c_write, .ctx = NULL};

    /* Initial boot with display online. */
    g_i2c_ok = true;
    g_i2c_writes = 0U;
    g_data_chunks = 0U;
    Oled_Init(&oled, &port, 0U);
    assert(oled.initialized && oled.present && g_last_addr == OLED_ADDR_7BIT);
    assert(oled.page_dirty == 0xFFU && g_i2c_writes == 28U);

    /* Minimal 2026 H-task render: only mode/state and latched elapsed time. */
    OledH26Status st = {.task_id = 3U, .state = 1U, .elapsed_ms = 12340U};
    Oled_RenderH26Status(&oled, &st);
    assert(strcmp(oled.last_line0, "TRK RUN") == 0);
    assert(strcmp(oled.last_line3, "TIME: 12.3 s") == 0);

    /* Flush all 8 initial dirty pages (8 pages * 5 steps * 2500 us = 100 ms, 10 Hz). */
    uint32_t t = 0U;
    for (unsigned i = 0U; i < OLED_PAGES * OLED_STEPS_PER_PAGE; ++i) {
        t += OLED_CHUNK_PERIOD_US;
        Oled_Poll(&oled, t);
    }
    assert(oled.page_dirty == 0U && g_data_chunks == 32U);
    assert(g_max_write_len == (1U + OLED_CHUNK_BYTES));

    /* Re-rendering identical status must not re-dirty any page. */
    Oled_RenderH26Status(&oled, &st);
    assert(oled.page_dirty == 0U);
    unsigned chunks_before = g_data_chunks;
    for (unsigned i = 0U; i < 8U; ++i) {
        t += OLED_CHUNK_PERIOD_US;
        Oled_Poll(&oled, t);
    }
    assert(g_data_chunks == chunks_before);

    /* Sequence terminal state updates only page 0 and page 3. */
    st.task_id = 4U;
    st.state = 2U;
    st.elapsed_ms = 18500U;
    Oled_RenderH26Status(&oled, &st);
    assert(strcmp(oled.last_line0, "SEQ DONE") == 0);
    assert(strcmp(oled.last_line3, "TIME: 18.5 s") == 0);
    assert(oled.page_dirty == ((1U << 0) | (1U << 3)));

    /* NACK disconnects cleanly and auto-recovers after OLED_RETRY_US. */
    g_i2c_ok = false;
    t += OLED_CHUNK_PERIOD_US;
    Oled_Poll(&oled, t);
    assert(!oled.present && oled.error_count == 1U);

    /* Retry before OLED_RETRY_US must be skipped. */
    g_i2c_ok = true;
    unsigned writes_before_retry = g_i2c_writes;
    Oled_Poll(&oled, t + OLED_RETRY_US - 1U);
    assert(!oled.present && g_i2c_writes == writes_before_retry);

    /* Retry at OLED_RETRY_US re-initializes and restores full refresh. */
    Oled_Poll(&oled, t + OLED_RETRY_US);
    assert(oled.present && oled.page_dirty == 0xFFU);

    printf("test_oled_ssd1306 PASS\n");
    return 0;
}
#endif
