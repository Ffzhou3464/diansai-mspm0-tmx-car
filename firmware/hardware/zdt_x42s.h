#ifndef ZDT_X42S_H
#define ZDT_X42S_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ZDT_X42S_DEFAULT_ADDR 0x01U
#define ZDT_X42S_CHECKSUM 0x6BU
#define ZDT_X42S_DEFAULT_PPR 3200U
#define ZDT_X42S_DEFAULT_BAUD 115200U /* ZDT X42S factory default 115200 bps */
#define ZDT_X42S_DEFAULT_LIMIT_CDEG 1000 /* +-10.00 deg */
#define ZDT_X42S_MIN_FRAME_GAP_US 2000U /* >= 2 ms inter-frame gap */

typedef struct {
    bool (*uart_write)(void *ctx, const uint8_t *data, size_t len);
    void (*delay_us)(void *ctx, uint32_t us);
    uint32_t (*now_us)(void *ctx);
    void *ctx;
} ZdtX42sPort;

typedef struct {
    uint8_t addr;
    uint32_t pulses_per_rev;
    int32_t min_cdeg;
    int32_t max_cdeg;
} ZdtX42sConfig;

typedef struct {
    ZdtX42sPort port;
    ZdtX42sConfig config;
    bool enabled;
    bool fast_pos_inited;
    bool last_clamped;
    int32_t last_target_cdeg;
    int32_t last_pulses;
    uint32_t tx_ok;
    uint32_t tx_err;
    uint32_t last_tx_us;
    bool has_sent_frame;
} ZdtX42s;

void ZdtX42s_Init(ZdtX42s *dev, const ZdtX42sPort *port, const ZdtX42sConfig *config);
bool ZdtX42s_SetLimitCdeg(ZdtX42s *dev, int32_t min_cdeg, int32_t max_cdeg);
int32_t ZdtX42s_ClampCdeg(const ZdtX42s *dev, int32_t angle_cdeg, bool *clamped);
int32_t ZdtX42s_CdegToPulses(const ZdtX42s *dev, int32_t angle_cdeg);

bool ZdtX42s_SetEnable(ZdtX42s *dev, bool enable);
bool ZdtX42s_HomeSingleTurn(ZdtX42s *dev);
bool ZdtX42s_SaveZero(ZdtX42s *dev);
bool ZdtX42s_EmergencyStop(ZdtX42s *dev);
bool ZdtX42s_FastPosInit(ZdtX42s *dev, uint16_t speed_rpm, uint8_t acc, bool absolute);
bool ZdtX42s_FastPosMoveCdeg(ZdtX42s *dev, int32_t angle_cdeg);
bool ZdtX42s_FastPosMoveCdegIfChanged(ZdtX42s *dev, int32_t angle_cdeg);

#ifndef ZDT_X42S_HOST_TEST
ZdtX42sPort ZdtX42s_Mspm0Port(void);
#endif

#endif
