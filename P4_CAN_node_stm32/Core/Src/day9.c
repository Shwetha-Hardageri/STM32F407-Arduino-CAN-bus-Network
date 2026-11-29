
#include "day9.h"
#include "dashboard.h"      /* throttle, thrAlive, thrMissed, thrResync, temp10 */
#include "can_diag.h"       /* diag_tx_allowed() */
#include "can_messages.h"
#include "logger.h"
#include <stdio.h>

/* ---------------- throttle frame integrity ---------------- */

static uint32_t thrOkCnt, crcErr, fmtErr, dupCnt;
static uint8_t  cntInit, prevCnt, crcGap;

uint8_t day9_throttle_rx(const CanFrame *f)
{
    if (f->dlc != MSG_THROTTLE_DLC) {
        fmtErr++;
        return 0;
    }

    if (!msg_throttle_crc_ok(f->data)) {
        crcErr++;
        crcGap++;
        return 0;
    }

    uint8_t cnt = f->data[1];

    if (cntInit) {
        uint8_t d = (uint8_t)(cnt - prevCnt);

        if (d == 0) {
            dupCnt++;
            return 0;
        }

        if (d >= 2 && d <= 5) {
            uint8_t gap = (uint8_t)(d - 1);
            uint8_t explained = (crcGap < gap) ? crcGap : gap;
            thrMissed += (uint32_t)(gap - explained);
        }
        else if (d != 1) {
            thrResync++;
        }
    }

    crcGap  = 0;
    prevCnt = cnt;
    cntInit = 1;

    thrOkCnt++;

    throttle = msg_throttle_raw(f->data);
    thrAlive = msg_throttle_alive(f->data);

    return 1;
}

/* ---------------- diagnostic request / response ---------------- */

static uint8_t  waiting;
static uint16_t reqDid;
static uint32_t t0, reqCnt, rspOk, rspNeg, rspTimeout, rspMismatch;

static void send_req(uint16_t did)
{
    if (!diag_tx_allowed()) {
        printf("DIAG: bus-off, request not sent\r\n");
        return;
    }

    CanFrame f;

    f.id = MSG_DIAG_REQ_ID;
    f.dlc = MSG_DIAG_DLC;

    f.data[0] = 0x03;
    f.data[1] = UDS_SVC_RDBI;
    f.data[2] = (uint8_t)(did >> 8);
    f.data[3] = (uint8_t)(did & 0xFF);

    if (!mcp_send(&f)) {
        printf("DIAG: TX buffer busy, press the key again\r\n");
        return;
    }

    logger_tx_hook(&f);
    reqCnt++;
    reqDid  = did;
    waiting = 1;
    t0      = HAL_GetTick();

    printf("DIAG: request 0x%03X  22 %02X %02X\r\n",
           MSG_DIAG_REQ_ID, f.data[2], f.data[3]);
}

static const char *nrc_name(uint8_t n)
{
    switch (n) {
    case UDS_NRC_SERVICE: return "serviceNotSupported";
    case UDS_NRC_LENGTH:  return "incorrectLength";
    case UDS_NRC_RANGE:   return "requestOutOfRange";
    default:              return "unknown";
    }
}

void day9_on_response(const CanFrame *f)
{
    if (!waiting) {
        printf("DIAG: response without request ignored\r\n");
        return;
    }

    uint32_t rtt = HAL_GetTick() - t0;

    if (f->dlc >= 4 && f->data[1] == UDS_NEG) {
        waiting = 0;
        rspNeg++;

        printf("DIAG: NEGATIVE response, service 0x%02X, NRC 0x%02X (%s)  rtt=%lu ms\r\n",
               f->data[2], f->data[3],
               nrc_name(f->data[3]),
               (unsigned long)rtt);
        return;
    }

    if (f->dlc >= 4 && f->data[1] == UDS_POS_RDBI) {
        uint16_t did = (uint16_t)(((uint16_t)f->data[2] << 8) |
                                  f->data[3]);

        if (did != reqDid) {
            rspMismatch++;
            printf("DIAG: DID mismatch (got 0x%04X)\r\n", did);
            return;
        }

        waiting = 0;
        rspOk++;

        if (did == DID_TEMP && f->dlc >= 6) {
            unsigned t = ((unsigned)f->data[4] << 8) | f->data[5];

            printf("DIAG: DID 0x%04X temperature = %u.%u C   (broadcast value %u.%u C)  rtt=%lu ms\r\n",
                   DID_TEMP,
                   t / 10, t % 10,
                   (unsigned)(temp10 / 10),
                   (unsigned)(temp10 % 10),
                   (unsigned long)rtt);
        }
        else if (did == DID_THROTTLE && f->dlc >= 5) {
            unsigned p10 = (unsigned)((uint32_t)f->data[4] * 1000u / 255u);

            printf("DIAG: DID 0x%04X throttle = %u.%u %%   (broadcast value %u)  rtt=%lu ms\r\n",
                   DID_THROTTLE,
                   p10 / 10, p10 % 10,
                   (unsigned)throttle,
                   (unsigned long)rtt);
        }
        else if (did == DID_UPTIME && f->dlc >= 8) {
            uint32_t s = ((uint32_t)f->data[4] << 24) |
                         ((uint32_t)f->data[5] << 16) |
                         ((uint32_t)f->data[6] << 8)  |
                         f->data[7];

            printf("DIAG: DID 0x%04X Uno uptime = %lu s  rtt=%lu ms\r\n",
                   DID_UPTIME,
                   (unsigned long)s,
                   (unsigned long)rtt);
        }
        else {
            printf("DIAG: DID 0x%04X, response too short (dlc=%u)\r\n",
                   did, f->dlc);
        }

        return;
    }

    rspMismatch++;
    printf("DIAG: malformed response\r\n");
}

void day9_task(void)
{
    if (waiting &&
        (HAL_GetTick() - t0) > MSG_DIAG_TIMEOUT_MS) {

        waiting = 0;
        rspTimeout++;

        printf("DIAG: TIMEOUT, no response to DID 0x%04X within %u ms\r\n",
               reqDid, MSG_DIAG_TIMEOUT_MS);
    }
}

static void print_stats(void)
{
    printf("D9: thr_ok=%lu crc_err=%lu fmt_err=%lu dup=%lu missed=%lu resync=%lu | diag req=%lu ok=%lu neg=%lu timeout=%lu mismatch=%lu\r\n",
           (unsigned long)thrOkCnt,
           (unsigned long)crcErr,
           (unsigned long)fmtErr,
           (unsigned long)dupCnt,
           (unsigned long)thrMissed,
           (unsigned long)thrResync,
           (unsigned long)reqCnt,
           (unsigned long)rspOk,
           (unsigned long)rspNeg,
           (unsigned long)rspTimeout,
           (unsigned long)rspMismatch);
}

uint8_t day9_key(int k)
{
    switch (k) {

    case '*': {
        static const uint16_t seq[4] = {
            DID_TEMP,
            DID_THROTTLE,
            DID_UPTIME,
            0x0999
        };

        static uint8_t idx;

        send_req(seq[idx]);
        idx = (uint8_t)((idx + 1) & 3);

        return 1;
    }

    case '#':
        print_stats();
        return 1;

    default:
        return 0;
    }
}
