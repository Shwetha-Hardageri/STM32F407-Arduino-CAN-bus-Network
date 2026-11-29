
/* can_messages.h : MESSAGE DATABASE
 * Shared by STM32 (C) and Uno (C++).
 * No hardware access in this file.
 */

#ifndef CAN_MESSAGES_H
#define CAN_MESSAGES_H

#include <stdint.h>

/* ===================== bus ===================== */

#define CAN_BITRATE_KBPS        125

/* ===================== message IDs ===================== */

#define MSG_THROTTLE_ID         0x100
#define MSG_TEMP_ID             0x200
#define MSG_CMD_ID              0x300
#define MSG_TEST_ID             0x555

/* Arbitration test (Day 7b) */

#define MSG_ARB_BLOCKER_ID      0x7F0
#define MSG_ARB_UNO_ID          0x150
#define MSG_ARB_STM_LOSE_ID     0x250
#define MSG_ARB_STM_WIN_ID      0x050

/* Diagnostics (Day 9) */

#define MSG_DIAG_REQ_ID         0x7DF
#define MSG_DIAG_RSP_ID         0x7E8
#define MSG_DIAG_DLC            4
#define MSG_DIAG_TIMEOUT_MS     100

#define UDS_SVC_RDBI            0x22
#define UDS_POS_RDBI            0x62
#define UDS_NEG                 0x7F

#define UDS_NRC_SERVICE         0x11
#define UDS_NRC_LENGTH          0x13
#define UDS_NRC_RANGE           0x31

#define DID_TEMP                0x0100
#define DID_THROTTLE            0x0101
#define DID_UPTIME              0x0102

/* ===================== data length (DLC) ===================== */

#define MSG_THROTTLE_DLC        3
#define MSG_TEMP_DLC            2
#define MSG_CMD_DLC             2
#define MSG_TEST_DLC            1

/* ===================== timing (ms) ===================== */

#define MSG_THROTTLE_CYCLE_MS   50
#define MSG_TEMP_CYCLE_MS       100
#define MSG_CMD_CYCLE_MS        100

#define MSG_THROTTLE_TIMEOUT_MS (3 * MSG_THROTTLE_CYCLE_MS)
#define MSG_TEMP_TIMEOUT_MS     (3 * MSG_TEMP_CYCLE_MS)
#define MSG_CMD_TIMEOUT_MS      500
#define MSG_SYNC_VALID_MS       300

/* Uno transmit slots */

#define SLOT_THROTTLE_A_MS      10
#define SLOT_TEMP_MS            35
#define SLOT_THROTTLE_B_MS      60
#define SLOT_TEST_MS            70

/* ===================== CRC-8 SAE-J1850 ===================== */
/* Polynomial: 0x1D, initial value: 0xFF, XOR-out: 0xFF.
 * Check value for "123456789": 0x4B.
 */

static inline uint8_t msg_crc8(const uint8_t *d, uint8_t n)
{
    uint8_t c = 0xFF;

    while (n--) {
        c ^= *d++;

        for (uint8_t i = 0; i < 8; i++) {
            c = (c & 0x80)
                ? (uint8_t)((c << 1) ^ 0x1D)
                : (uint8_t)(c << 1);
        }
    }

    return (uint8_t)(c ^ 0xFF);
}

/* ===================== signals and scaling ===================== */

/* 0x100:
 * B0 = throttle raw (0..255)
 * B1 = rolling counter
 * B2 = CRC-8 over B0 and B1
 */

static inline uint16_t msg_throttle_pct10(uint8_t raw)
{
    return (uint16_t)((uint32_t)raw * 1000u / 255u);
}

static inline void msg_throttle_pack(uint8_t *d, uint8_t raw, uint8_t alive)
{
    d[0] = raw;
    d[1] = alive;
    d[2] = msg_crc8(d, 2);
}

static inline uint8_t msg_throttle_crc_ok(const uint8_t *d)
{
    return msg_crc8(d, 2) == d[2];
}

static inline uint8_t msg_throttle_raw(const uint8_t *d)
{
    return d[0];
}

static inline uint8_t msg_throttle_alive(const uint8_t *d)
{
    return d[1];
}

/* 0x200:
 * B0:B1 = temperature, big-endian, 0.1 C per bit.
 */

static inline void msg_temp_pack(uint8_t *d, uint16_t t10)
{
    d[0] = (uint8_t)(t10 >> 8);
    d[1] = (uint8_t)(t10 & 0xFF);
}

static inline uint16_t msg_temp_unpack(const uint8_t *d)
{
    return (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
}

/* 0x300:
 * B0 bit0 = fan, bit1 = lamp
 * B1 = alive counter
 */

static inline void msg_cmd_pack(uint8_t *d, uint8_t fan,
                                uint8_t lamp, uint8_t alive)
{
    d[0] = (uint8_t)((fan ? 0x01 : 0x00) |
                    (lamp ? 0x02 : 0x00));
    d[1] = alive;
}

static inline uint8_t msg_cmd_fan(const uint8_t *d)
{
    return (uint8_t)(d[0] & 0x01);
}

static inline uint8_t msg_cmd_lamp(const uint8_t *d)
{
    return (uint8_t)((d[0] >> 1) & 0x01);
}

/* ===================== acceptance filters ===================== */

/* STM32 accepts:
 * MSG_THROTTLE_ID, MSG_TEMP_ID, MSG_DIAG_RSP_ID
 *
 * Uno accepts:
 * MSG_CMD_ID, MSG_DIAG_REQ_ID,
 * MSG_ARB_STM_LOSE_ID, MSG_ARB_STM_WIN_ID
 *
 * Other frames are rejected by hardware filters.
 */

#endif /* CAN_MESSAGES_H */
