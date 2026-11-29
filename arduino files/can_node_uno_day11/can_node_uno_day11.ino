// Uno node: sensors + commands.
// Driver = MCP2515 library | Message database = can_messages.h | Application = this file.

#include <SPI.h>
#include <mcp2515.h>
#include <stdio.h>
#include <string.h>
#include "can_messages.h"

#define BITRATE_KBPS       CAN_BITRATE_KBPS
#define UNO_SEND_PERIODIC  1
#define UNO_SYNC_TO_CMD    1
#define UNO_FILTERS        1
#define UNO_SEND_NOISE     1
#define SIMULATE_TEMP      1
#define UNO_ARB_TEST       1

const uint8_t PIN_FAN  = 4;
const uint8_t PIN_LAMP = 5;
const uint8_t PIN_TRIG = 3;       // -> STM32 PD0

MCP2515 mcp(10);

uint16_t curKbps = BITRATE_KBPS;

// ---- Day 8 state ----
const uint16_t BUSOFF_HARD_MS = 1000;

uint8_t  busOff = 0, lastEflg = 0;
uint32_t boSince = 0;
uint16_t boCount = 0, recoverCount = 0, hardCount = 0;

const uint16_t RX_QUIET_LOG_MS = 500;
const uint16_t RX_WATCHDOG_MS  = 1500;

uint32_t lastAnyRx = 0;
uint8_t  quietLogged = 0;
uint16_t quietCount = 0, wdCount = 0;

uint8_t  lastThr = 0;
uint16_t lastT10 = 0;
uint8_t  thrAlive = 0;

uint8_t latencyTestActive = 0;
uint8_t latencyTestValue = 0;

uint8_t  cmdFan = 0, cmdLamp = 0, cmdSeen = 0;
uint32_t lastCmdMs = 0;
uint16_t cmdCount = 0;
uint16_t rxOther = 0;

uint8_t  injCorrupt = 0, injSkip = 0;
uint16_t corruptedCnt = 0, skippedCnt = 0, udsCount = 0;

// -----------------------------------------------------------------------------
// Common helpers
// -----------------------------------------------------------------------------

uint16_t readAvg(uint8_t pin)
{
    uint32_t s = 0;

    for (uint8_t i = 0; i < 4; i++)
        s += analogRead(pin);

    return s / 4;
}

// -----------------------------------------------------------------------------
// Message encoders
// -----------------------------------------------------------------------------

void encThrottle(struct can_frame &f)
{
    if (latencyTestActive)
        lastThr = latencyTestValue;
    else
        lastThr = readAvg(A0) >> 2;

    msg_throttle_pack(f.data, lastThr, thrAlive++);
}

void encTemp(struct can_frame &f)
{
#if SIMULATE_TEMP
    uint16_t ph = (millis() / 100) % 200;
    lastT10 = 200 + (ph < 100 ? ph : 199 - ph);
#else
    lastT10 = (uint32_t)readAvg(A1) * 5000UL / 1024UL;
#endif

    msg_temp_pack(f.data, lastT10);
}

void encNoise(struct can_frame &f)
{
    f.data[0] = 0xA5;
}

// -----------------------------------------------------------------------------
// Transmit message table
// -----------------------------------------------------------------------------

struct TxMsg {
    uint16_t id;
    uint8_t  dlc;
    uint16_t periodMs;
    uint16_t offsetMs;
    void (*encode)(struct can_frame &f);
    uint32_t nextDue;
    uint16_t okCount, failCount;
};

void sendTx(TxMsg &m);

TxMsg txTable[] = {
    {
        MSG_THROTTLE_ID,
        MSG_THROTTLE_DLC,
        MSG_THROTTLE_CYCLE_MS,
        0,
        encThrottle,
        0, 0, 0
    },
    {
        MSG_TEMP_ID,
        MSG_TEMP_DLC,
        MSG_TEMP_CYCLE_MS,
        25,
        encTemp,
        0, 0, 0
    },
#if UNO_SEND_NOISE
    {
        MSG_TEST_ID,
        MSG_TEST_DLC,
        MSG_CMD_CYCLE_MS,
        SLOT_TEST_MS,
        encNoise,
        0, 0, 0
    },
#endif
};

const uint8_t N_TX = sizeof(txTable) / sizeof(txTable[0]);

void sendTx(TxMsg &m)
{
    if (busOff)
        return;

    struct can_frame f;

    f.can_id  = m.id;
    f.can_dlc = m.dlc;

    m.encode(f);

    // Day 9 fault injection on throttle frames.
    // Corruption happens AFTER CRC generation.
    if (m.id == MSG_THROTTLE_ID) {

        if (injSkip) {
            injSkip--;
            skippedCnt++;
            return;
        }

        if (injCorrupt) {
            injCorrupt--;
            corruptedCnt++;
            f.data[0] ^= 0x10;
        }
    }

    if (mcp.sendMessage(&f) == MCP2515::ERROR_OK)
        m.okCount++;
    else
        m.failCount++;
}

// -----------------------------------------------------------------------------
// Command-synchronised slot schedule
// -----------------------------------------------------------------------------

#if UNO_SYNC_TO_CMD

struct Slot {
    uint16_t offsetMs;
    uint8_t msg;
};

const Slot slots[] = {
    { SLOT_THROTTLE_A_MS, 0 },
    { SLOT_TEMP_MS,       1 },
    { SLOT_THROTTLE_B_MS, 0 },
#if UNO_SEND_NOISE
    { SLOT_TEST_MS,       2 },
#endif
};

const uint8_t N_SLOTS = sizeof(slots) / sizeof(slots[0]);

uint32_t syncMs = 0;
uint8_t slotMask = 0, haveSync = 0;

#endif

// -----------------------------------------------------------------------------
// Day 9: UDS ReadDataByIdentifier responder
// -----------------------------------------------------------------------------

void udsNegative(uint8_t svc, uint8_t nrc)
{
    struct can_frame o;

    o.can_id  = MSG_DIAG_RSP_ID;
    o.can_dlc = MSG_DIAG_DLC;

    o.data[0] = 0x03;
    o.data[1] = UDS_NEG;
    o.data[2] = svc;
    o.data[3] = nrc;

    mcp.sendMessage(&o);
}

void handleUds(const struct can_frame &r)
{
    udsCount++;

    if (busOff || r.can_dlc < 2)
        return;

    uint8_t len = r.data[0];
    uint8_t svc = r.data[1];

    if (len == 0 || len > 7 || (uint8_t)(len + 1) > r.can_dlc)
        return;

    if (svc != UDS_SVC_RDBI) {
        udsNegative(svc, UDS_NRC_SERVICE);
        return;
    }

    if (len != 3) {
        udsNegative(svc, UDS_NRC_LENGTH);
        return;
    }

    uint16_t did =
        ((uint16_t)r.data[2] << 8) |
        r.data[3];

    struct can_frame o;

    o.can_id = MSG_DIAG_RSP_ID;

    o.data[1] = UDS_POS_RDBI;
    o.data[2] = r.data[2];
    o.data[3] = r.data[3];

    if (did == DID_TEMP) {

        // Temperature: 0.1 C per bit.
        o.data[0] = 5;
        o.can_dlc = 6;

        o.data[4] = lastT10 >> 8;
        o.data[5] = lastT10 & 0xFF;

    } else if (did == DID_THROTTLE) {

        // Throttle raw value: 0..255.
        o.data[0] = 4;
        o.can_dlc = 5;

        o.data[4] = lastThr;

    } else if (did == DID_UPTIME) {

        // Uno uptime in seconds.
        uint32_t up = millis() / 1000UL;

        o.data[0] = 7;
        o.can_dlc = 8;

        o.data[4] = up >> 24;
        o.data[5] = up >> 16;
        o.data[6] = up >> 8;
        o.data[7] = up;

    } else {

        udsNegative(svc, UDS_NRC_RANGE);
        return;
    }

    mcp.sendMessage(&o);
}

// -----------------------------------------------------------------------------
// CAN receive handling
// -----------------------------------------------------------------------------

void handleRx()
{
    struct can_frame r;

    while (mcp.readMessage(&r) == MCP2515::ERROR_OK) {

        uint32_t t = millis();

        if (quietLogged) {
            Serial.print(F("["));
            Serial.print(t);
            Serial.print(F(" ms] RX resumed after "));
            Serial.print(t - lastAnyRx);
            Serial.println(F(" ms"));

            quietLogged = 0;
        }

        lastAnyRx = t;

        uint16_t id = r.can_id & CAN_SFF_MASK;

        if (id == MSG_CMD_ID && r.can_dlc >= MSG_CMD_DLC) {

            cmdFan  = msg_cmd_fan(r.data);
            cmdLamp = msg_cmd_lamp(r.data);

            lastCmdMs = t;
            cmdSeen = 1;
            cmdCount++;

#if UNO_SYNC_TO_CMD
            syncMs = lastCmdMs;
            slotMask = 0;
            haveSync = 1;
#endif

        } else if (id == MSG_DIAG_REQ_ID) {

            handleUds(r);

        } else {

            rxOther++;
        }
    }
}

// -----------------------------------------------------------------------------
// CAN controller initialisation
// -----------------------------------------------------------------------------

void initCan()
{
    mcp.reset();
    delay(100);

    mcp.setBitrate(
        curKbps == 50 ? CAN_50KBPS : CAN_125KBPS,
        MCP_8MHZ
    );

#if UNO_FILTERS

    // RXB0: mask 0 + filters 0..1.
    // RXB1: mask 1 + filters 2..5.
    // Compare all 11 standard ID bits.

    mcp.setFilterMask(MCP2515::MASK0, false, 0x7FF);
    mcp.setFilterMask(MCP2515::MASK1, false, 0x7FF);

    mcp.setFilter(MCP2515::RXF0, false, MSG_CMD_ID);
    mcp.setFilter(MCP2515::RXF1, false, MSG_ARB_STM_LOSE_ID);
    mcp.setFilter(MCP2515::RXF2, false, MSG_ARB_STM_WIN_ID);
    mcp.setFilter(MCP2515::RXF3, false, MSG_DIAG_REQ_ID);
    mcp.setFilter(MCP2515::RXF4, false, MSG_CMD_ID);
    mcp.setFilter(MCP2515::RXF5, false, MSG_CMD_ID);

#endif

    mcp.setNormalMode();
}

// -----------------------------------------------------------------------------
// Day 7b: controlled arbitration test
// -----------------------------------------------------------------------------

#if UNO_ARB_TEST

// Returns:
//  1 = Uno won
//  2 = STM32 won
//  0 = Uno frame did not complete
// -1 = STM32 did not answer

int8_t arbOnce(uint16_t &stmId, uint32_t &tTx, uint32_t &tRx)
{
    struct can_frame blk, me, r;

    blk.can_id = MSG_ARB_BLOCKER_ID;
    blk.can_dlc = 8;
    memset(blk.data, 0, 8);

    me.can_id = MSG_ARB_UNO_ID;
    me.can_dlc = 2;
    me.data[0] = 0xAA;
    me.data[1] = 0x55;

    while (mcp.readMessage(&r) == MCP2515::ERROR_OK) {
    }

    mcp.sendMessage(&blk);

    digitalWrite(PIN_TRIG, HIGH);

    mcp.sendMessage(&me);

    uint32_t t0 = micros();

    tTx = 0;
    tRx = 0;
    stmId = 0;

    while ((micros() - t0) < 30000UL && !(tTx && tRx)) {

        if (!tTx && !(mcp.getStatus() & 0x10))
            tTx = micros() - t0;

        if (!tRx && mcp.readMessage(&r) == MCP2515::ERROR_OK) {

            uint16_t id = r.can_id & CAN_SFF_MASK;

            if (id == MSG_ARB_STM_LOSE_ID ||
                id == MSG_ARB_STM_WIN_ID) {

                tRx = micros() - t0;
                stmId = id;
            }
        }
    }

    digitalWrite(PIN_TRIG, LOW);

    if (!tRx) {
        initCan();
        return -1;
    }

    if (!tTx) {
        initCan();
        return 0;
    }

    return (tTx < tRx) ? 1 : 2;
}

void arbCommand(char c)
{
    uint16_t stmId;
    uint32_t tTx, tRx;

    if (c == 'a') {

        int8_t w = arbOnce(stmId, tTx, tRx);

        Serial.print(F("ARB: Uno 0x"));
        Serial.print(MSG_ARB_UNO_ID, HEX);

        Serial.print(F(" done at "));
        Serial.print(tTx);

        Serial.print(F(" us, STM32 0x"));
        Serial.print(stmId, HEX);

        Serial.print(F(" received at "));
        Serial.print(tRx);

        Serial.print(F(" us -> "));

        if (w == 1)
            Serial.println(F("UNO won"));
        else if (w == 2)
            Serial.println(F("STM32 won"));
        else if (w == 0)
            Serial.println(F("my frame did not complete (timeout)"));
        else
            Serial.println(F("STM32 silent: press key 6 on STM32, check D3 -> PD0"));

    } else if (c == 'r') {

        uint8_t unoW = 0;
        uint8_t stmW = 0;
        uint8_t to = 0;
        uint8_t silent = 0;
        uint8_t unexpected = 0;

        uint16_t lastId = 0;

        for (uint8_t i = 0; i < 20; i++) {

            int8_t w = arbOnce(stmId, tTx, tRx);

            if (w == 1) {
                unoW++;
                lastId = stmId;

                if (!(MSG_ARB_UNO_ID < stmId))
                    unexpected++;

            } else if (w == 2) {
                stmW++;
                lastId = stmId;

                if (MSG_ARB_UNO_ID < stmId)
                    unexpected++;

            } else if (w == 0) {
                to++;
            } else {
                silent++;
            }

            delay(150);
        }

        Serial.print(F("ARB x20: stmId=0x"));
        Serial.print(lastId, HEX);

        Serial.print(F(" uno_won="));
        Serial.print(unoW);

        Serial.print(F(" stm_won="));
        Serial.print(stmW);

        Serial.print(F(" wrong_winner="));
        Serial.print(unexpected);

        Serial.print(F(" timeout="));
        Serial.print(to);

        Serial.print(F(" silent="));
        Serial.print(silent);

        Serial.print(F(" | TEC="));
        Serial.print(mcp.errorCountTX());

        Serial.print(F(" REC="));
        Serial.println(mcp.errorCountRX());
    }
}

#endif

// -----------------------------------------------------------------------------
// Day 8: error flags, counters and bus-off recovery
// -----------------------------------------------------------------------------

void printFlags(uint8_t e)
{
    Serial.print(F("EFLG=0x"));
    Serial.print(e, HEX);
    Serial.print(F(" ["));

    if (e & 0x01) Serial.print(F("EWARN "));
    if (e & 0x02) Serial.print(F("RXWAR "));
    if (e & 0x04) Serial.print(F("TXWAR "));
    if (e & 0x08) Serial.print(F("RXEP "));
    if (e & 0x10) Serial.print(F("TXEP "));
    if (e & 0x20) Serial.print(F("TXBO "));
    if (e & 0x40) Serial.print(F("RX0OVR "));
    if (e & 0x80) Serial.print(F("RX1OVR "));

    Serial.print(F("] TEC="));
    Serial.print(mcp.errorCountTX());

    Serial.print(F(" REC="));
    Serial.println(mcp.errorCountRX());
}

void unoDiag()
{
    static uint32_t next = 0;

    uint32_t now = millis();

    if ((int32_t)(now - next) < 0)
        return;

    next = now + 50;

    uint8_t e = mcp.getErrorFlags();

    if (e & 0xC0)
        mcp.clearRXnOVRFlags();

    // ---- RX watchdog ----

    uint32_t quiet = now - lastAnyRx;

    if (quiet >= RX_QUIET_LOG_MS && !quietLogged) {

        quietLogged = 1;
        quietCount++;

        Serial.print(F("["));
        Serial.print(now);
        Serial.print(F(" ms] RX QUIET "));
        Serial.print(quiet);

        Serial.print(F(" ms: ST=0x"));
        Serial.print(mcp.getStatus(), HEX);

        Serial.print(F(" IF=0x"));
        Serial.print(mcp.getInterrupts(), HEX);

        Serial.print(F(" IE=0x"));
        Serial.print(mcp.getInterruptMask(), HEX);

        Serial.print(F(" "));
        printFlags(e);
    }

    if (quiet >= RX_WATCHDOG_MS) {

        wdCount++;

        Serial.print(F("["));
        Serial.print(now);
        Serial.println(F(" ms] RX WATCHDOG: controller re-init"));

        initCan();

        lastAnyRx = millis();
        quietLogged = 0;
    }

    // ---- Error state changes ----

    uint8_t st = e & 0x3F;

    if (st != lastEflg) {

        Serial.print(F("["));
        Serial.print(now);
        Serial.print(F(" ms] EVT "));

        printFlags(e);

        lastEflg = st;
    }

    // ---- Bus-off detection and recovery ----

    if (e & 0x20) {

        if (!busOff) {

            busOff = 1;
            boSince = now;
            boCount++;

            Serial.print(F("["));
            Serial.print(now);
            Serial.println(F(" ms] BUS-OFF: TX stopped, waiting for recovery"));

        } else if ((now - boSince) >= BUSOFF_HARD_MS) {

            hardCount++;

            Serial.print(F("["));
            Serial.print(now);
            Serial.println(F(" ms] HARD RECOVERY: controller reset"));

            initCan();

            boSince = now;
        }

    } else if (busOff) {

        busOff = 0;
        recoverCount++;

        Serial.print(F("["));
        Serial.print(now);
        Serial.print(F(" ms] bus-off RECOVERED after "));
        Serial.print(now - boSince);
        Serial.println(F(" ms"));
    }
}

// -----------------------------------------------------------------------------
// Latency test
// -----------------------------------------------------------------------------

void latencyTestCommand()
{
    latencyTestActive = 1;

    // Alternate across the STM32 threshold (127).
    latencyTestValue = (lastThr > 127) ? 0 : 255;

    // Trigger STM32 first, while it still has the old throttle state.
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(100);
    digitalWrite(PIN_TRIG, LOW);

    // Transmit the new throttle value with valid counter and CRC.
    struct can_frame f;

    f.can_id = MSG_THROTTLE_ID;
    f.can_dlc = MSG_THROTTLE_DLC;

    encThrottle(f);

    if (mcp.sendMessage(&f) == MCP2515::ERROR_OK) {

        Serial.print(F("LATENCY TEST: throttle -> "));
        Serial.println(latencyTestValue);

    } else {

        Serial.println(F("LATENCY TEST: CAN transmit failed"));
    }
}

// -----------------------------------------------------------------------------
// Setup
// -----------------------------------------------------------------------------

void setup()
{
    Serial.begin(115200);

    pinMode(PIN_FAN, OUTPUT);
    pinMode(PIN_LAMP, OUTPUT);
    pinMode(PIN_TRIG, OUTPUT);

    digitalWrite(PIN_FAN, LOW);
    digitalWrite(PIN_LAMP, LOW);
    digitalWrite(PIN_TRIG, LOW);

    delay(500);

    initCan();

    uint32_t t0 = millis();

    lastAnyRx = t0;

    for (uint8_t i = 0; i < N_TX; i++)
        txTable[i].nextDue = t0 + txTable[i].offsetMs;

    Serial.print(F("=== UNO NODE "));
    Serial.print(BITRATE_KBPS);
    Serial.print(F("k, "));

    Serial.print(UNO_SYNC_TO_CMD ? F("slot schedule, ") : F("free-running, "));

    Serial.println(
        UNO_FILTERS
        ? F("filters CMD/ARB/DIAG, arb test: 'a' 'r' ===")
        : F("no filters ===")
    );
}

// -----------------------------------------------------------------------------
// Main loop
// -----------------------------------------------------------------------------

void loop()
{
#if UNO_ARB_TEST

    if (Serial.available()) {

        char c = Serial.read();

        if (c == 'b') {

            curKbps = (curKbps == 125) ? 50 : 125;

            initCan();

            Serial.print(F("BAUD -> "));
            Serial.print(curKbps);
            Serial.println(F(" kbps (the STM32 stays at 125)"));

        } else if (c == 'x' || c == 'X') {

            injCorrupt = (c == 'X') ? 3 : 1;

            Serial.print(F("INJECT: corrupting next "));
            Serial.print(injCorrupt);
            Serial.println(F(" throttle frame(s)"));

        } else if (c == 'm' || c == 'M') {

            injSkip = (c == 'M') ? 3 : 1;

            Serial.print(F("INJECT: dropping next "));
            Serial.print(injSkip);
            Serial.println(F(" throttle frame(s)"));

        } else if (c == 'e') {

            printFlags(mcp.getErrorFlags());

            Serial.print(F("busoff="));
            Serial.print(boCount);

            Serial.print(F(" recovered="));
            Serial.print(recoverCount);

            Serial.print(F(" hard="));
            Serial.print(hardCount);

            Serial.print(F(" quiet="));
            Serial.print(quietCount);

            Serial.print(F(" wd="));
            Serial.print(wdCount);

            Serial.print(F(" uds="));
            Serial.print(udsCount);

            Serial.print(F(" corrupted="));
            Serial.print(corruptedCnt);

            Serial.print(F(" skipped="));
            Serial.println(skippedCnt);

        } else if (c == 'l') {

            latencyTestCommand();

        } else if (c == 'L') {

            latencyTestActive = 0;
            Serial.println(F("LATENCY TEST: pot control restored"));

        } else {

            arbCommand(c);
        }
    }

#endif

    unoDiag();

    handleRx();

    uint32_t now = millis();

    // ---- Transmit ----

#if UNO_SEND_PERIODIC

#if UNO_SYNC_TO_CMD

    if (haveSync) {

        uint32_t age = now - syncMs;

        if (age < MSG_SYNC_VALID_MS) {

            for (uint8_t i = 0; i < N_SLOTS; i++) {

                if (!(slotMask & (1 << i)) &&
                    age >= slots[i].offsetMs) {

                    sendTx(txTable[slots[i].msg]);

                    slotMask |= (1 << i);
                }
            }
        }
    }

#else

    for (uint8_t i = 0; i < N_TX; i++) {

        TxMsg &m = txTable[i];

        if ((int32_t)(now - m.nextDue) >= 0) {

            m.nextDue += m.periodMs;

            if ((int32_t)(now - m.nextDue) >= 0)
                m.nextDue = now + m.periodMs;

            sendTx(m);
        }
    }

#endif
#endif

    // ---- Outputs with fail-safe ----

    uint8_t alive =
        cmdSeen &&
        ((uint32_t)(millis() - lastCmdMs) < MSG_CMD_TIMEOUT_MS);

    digitalWrite(
        PIN_FAN,
        (alive && cmdFan) ? HIGH : LOW
    );

    digitalWrite(
        PIN_LAMP,
        (alive && cmdLamp) ? HIGH : LOW
    );

    // ---- Status line twice a second ----

    static uint32_t nextPrint = 0;

    if ((int32_t)(now - nextPrint) >= 0) {

        nextPrint = now + 500;

        char buf[240];

        uint16_t noiseOk = 0;

#if UNO_SEND_NOISE
        noiseOk = txTable[2].okCount;
#endif

        snprintf(
            buf,
            sizeof(buf),
            "thr=%u t10=%u | fan=%u lamp=%u cmd=%u%s other=%u | "
            "100 ok=%u fail=%u | 200 ok=%u fail=%u | 555 sent=%u | "
            "EFLG=0x%02X bo=%u q=%u wd=%u ST=%02X IF=%02X IE=%02X | "
            "TEC=%u REC=%u",

            lastThr,
            lastT10,
            alive && cmdFan,
            alive && cmdLamp,
            cmdCount,
            alive ? "" : "(timeout)",
            rxOther,

            txTable[0].okCount,
            txTable[0].failCount,
            txTable[1].okCount,
            txTable[1].failCount,

            noiseOk,
            mcp.getErrorFlags(),
            boCount,
            quietCount,
            wdCount,

            mcp.getStatus(),
            mcp.getInterrupts(),
            mcp.getInterruptMask(),

            mcp.errorCountTX(),
            mcp.errorCountRX()
        );

        Serial.println(buf);
    }
}
