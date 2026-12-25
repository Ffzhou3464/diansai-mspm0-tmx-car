#ifndef ZDT_X42S_H
#define ZDT_X42S_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ZDT_X42S_DEFAULT_ADDR 0x01U
#define ZDT_X42S_CHECKSUM 0x6BU
#define ZDT_X42S_DEFAULT_PPR 12800U /* 200 full steps * 64 microsteps = 0.028125 deg/pulse */
#define ZDT_X42S_DEFAULT_BAUD 115200U /* ZDT X42S factory default 115200 bps */
#define ZDT_X42S_DEFAULT_SPEED_RPM 300U
#define ZDT_X42S_DEFAULT_ACC 200U
#define ZDT_X42S_DEFAULT_LIMIT_CDEG 1000 /* +-10.00 deg */
#define ZDT_X42S_MIN_FRAME_GAP_US 2000U /* >= 2 ms silent idle gap on wire */
#define ZDT_X42S_BYTE_TIME_US 90U /* ~86.8 us/byte at 115200 8N1 rounded up */
#define ZDT_X42S_QUEUE_SLOTS 4U
#define ZDT_X42S_MAX_FRAME_LEN 16U

typedef struct {
    bool (*uart_write)(void *ctx, const uint8_t *data, size_t len);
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
    bool pos_ready;
    bool has_pos_cmd;
    bool last_clamped;
    uint16_t speed_rpm;
    uint8_t acc;
    bool absolute;
    int32_t last_target_cdeg;
    int32_t last_pulses;
    uint32_t tx_ok;
    uint32_t tx_err;
    uint32_t tx_coalesced;
    uint32_t last_tx_us;
    uint32_t tx_gap_us;
    bool has_sent_frame;
    uint8_t q_frames[ZDT_X42S_QUEUE_SLOTS][ZDT_X42S_MAX_FRAME_LEN];
    uint8_t q_lens[ZDT_X42S_QUEUE_SLOTS];
    bool q_is_pos[ZDT_X42S_QUEUE_SLOTS];
    uint8_t q_head;
    uint8_t q_tail;
    uint8_t q_count;
    uint8_t rx_buf[4];
    uint8_t rx_pos;
    uint32_t rx_ack_ok;
    uint32_t rx_ack_err;
    uint32_t rx_reached;
    uint8_t last_rx_err;
} ZdtX42s;

void ZdtX42s_Init(ZdtX42s *dev, const ZdtX42sPort *port, const ZdtX42sConfig *config);
bool ZdtX42s_SetLimitCdeg(ZdtX42s *dev, int32_t min_cdeg, int32_t max_cdeg);
int32_t ZdtX42s_ClampCdeg(const ZdtX42s *dev, int32_t angle_cdeg, bool *clamped);
int32_t ZdtX42s_CdegToPulses(const ZdtX42s *dev, int32_t angle_cdeg);

bool ZdtX42s_SetEnable(ZdtX42s *dev, bool enable);
bool ZdtX42s_HomeSingleTurn(ZdtX42s *dev);
bool ZdtX42s_SaveZero(ZdtX42s *dev);
bool ZdtX42s_EmergencyStop(ZdtX42s *dev);
bool ZdtX42s_SetPosProfile(ZdtX42s *dev, uint16_t speed_rpm, uint8_t acc, bool absolute);
bool ZdtX42s_PosMoveCdeg(ZdtX42s *dev, int32_t angle_cdeg);
bool ZdtX42s_PosMoveCdegIfChanged(ZdtX42s *dev, int32_t angle_cdeg);
void ZdtX42s_Poll(ZdtX42s *dev, uint32_t now_us);
void ZdtX42s_FeedRxByte(ZdtX42s *dev, uint8_t byte);

#ifndef ZDT_X42S_HOST_TEST
ZdtX42sPort ZdtX42s_Mspm0Port(void);
void ZdtX42s_Mspm0Poll(ZdtX42s *dev, uint32_t now_us);
#endif

#endif
