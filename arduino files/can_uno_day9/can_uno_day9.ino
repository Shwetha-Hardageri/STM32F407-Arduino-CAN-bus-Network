// Uno node, 125 kbps, 8 MHz MCP2515.
//  TX 0x100  throttle (pot A0) + alive counter     nominal every 50 ms
//  TX 0x200  temperature, 0.1 C/bit, big-endian    nominal every 100 ms
//  TX 0x555  test frame ("noise"), once per cycle   -> the STM32 filters should drop it
//  RX 0x300  command from the STM32: B0 bit0 = fan, bit1 = lamp (1 = on), B1 = alive counter
// Outputs: D4 LED = fan, D5 LED = lamp. Fail-safe: both go off if no 0x300 arrives for 500 ms.
//
// Day 9: data integrity + diagnostics
//   0x100 throttle is now DLC 3: B0 throttle, B1 rolling counter 0..255, B2 CRC-8 (SAE-J1850) over B0..B1
//   RX 0x7DF diagnostic request  [03][22][DIDh][DIDl]  ->  TX 0x7E8 response [len][62][DIDh][DIDl][data]
//        or negative response [03][7F][22][NRC]. DIDs: 0x0100 temperature, 0x0101 throttle, 0x0102 uptime (s)
//   Fault injection (Serial Monitor): 'x' corrupt 1 throttle frame, 'X' corrupt 3, 'm' skip 1, 'M' skip 3
//
// Day 8: error handling
//   - reads EFLG + TEC/REC every 50 ms, logs every change as "EVT ..."
//   - bus-off: stops transmitting, waits for the hardware recovery, hard re-init after 1 s
//   - Serial 'b' = toggle this node between 125 and 50 kbps (baud-rate mismatch test, no re-flash needed)
//   - Serial 'e' = dump decoded flags and counters
//   - RX watchdog: if NO frame at all arrives for 500 ms it logs the raw controller state (ST/IF/IE) once,
//     after 1500 ms it re-initialises the controller. Status line shows ST (READ STATUS), IF (CANINTF), IE (CANINTE).
//
// Day 7b: arbitration test (UNO_ARB_TEST = 1)
//   Serial Monitor 115200:  'a' = one collision,  'r' = 20 collisions with summary
//   Wire: Uno D3 --1k--> STM32 PD0 (2k from PD0 to GND). On the STM32 press key 6 first (arbitration mode).
//   Sequence of one run:
//     1. Uno sends a blocker frame 0x7F0 (8 zero bytes, ~1 ms)      -> TXB0
//     2. Uno raises D3, STM32 queues its frame (0x250 or 0x050)
//     3. Uno queues its own frame 0x150                             -> TXB1
//     4. when the blocker ends, both frames start together: the LOWER ID wins.
#include <SPI.h>
#include <mcp2515.h>
#include <stdio.h>
#include <string.h>

#define BITRATE_KBPS       125     // 50 or 125. Both nodes MUST use the same value.
#define UNO_SEND_PERIODIC  1       // 0 = receive-only test (no sensor frames)
#define UNO_SYNC_TO_CMD    1       // 1 = slot schedule after each 0x300, 0 = free-running timer
#define UNO_FILTERS        1       // 1 = hardware filters (0x300, 0x250, 0x050), 0 = accept every ID
#define UNO_SEND_NOISE     1       // 1 = also send a 0x555 test frame every cycle
#define SIMULATE_TEMP      1       // 1 = ramp 20.0..29.9 C (no sensor needed), 0 = real LM35 on A1
#define UNO_ARB_TEST       1       // 1 = enable the arbitration test commands
#define UNO_FILTERS        1
#define UNO_SEND_NOISE     1

const uint8_t  PIN_FAN  = 4;
const uint8_t  PIN_LAMP = 5;
const uint8_t  PIN_TRIG = 3;                 // -> STM32 PD0
const uint16_t CMD_TIMEOUT_MS = 500;
const uint16_t SYNC_VALID_MS  = 300;

const uint16_t ARB_BLK_ID  = 0x7F0;          // blocker, rejected by the STM32 filters
const uint16_t ARB_UNO_ID  = 0x150;          // Uno test ID: beats 0x250, loses against 0x050
const uint16_t ARB_STM_LOSE = 0x250;
const uint16_t ARB_STM_WIN  = 0x050;

MCP2515 mcp(10);

uint16_t curKbps = BITRATE_KBPS;          // changed at run time by the 'b' command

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
uint16_t rxOther = 0;              // frames with an ID other than 0x300 that reached the Uno

uint16_t readAvg(uint8_t pin) {
  uint32_t s = 0;
  for (uint8_t i = 0; i < 4; i++) s += analogRead(pin);
  return s / 4;
}

// CRC-8 SAE-J1850: poly 0x1D, init 0xFF, xor-out 0xFF (check value of "123456789" is 0x4B)
uint8_t crc8(const uint8_t *d, uint8_t n) {
  uint8_t c = 0xFF;
  while (n--) {
    c ^= *d++;
    for (uint8_t i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x1D) : (uint8_t)(c << 1);
  }
  return c ^ 0xFF;
}

uint8_t  injCorrupt = 0, injSkip = 0;          // frames still to corrupt / to leave out
uint16_t corruptedCnt = 0, skippedCnt = 0, udsCount = 0;

void encThrottle(struct can_frame &f) {
  if (latencyTestActive) {
    lastThr = latencyTestValue;
  } else {
    lastThr = readAvg(A0) >> 2;
  }
  f.data[0] = lastThr;
  f.data[1] = thrAlive++;                       // rolling counter, wraps at 255
  f.data[2] = crc8(f.data, 2);                  // checksum over throttle + counter
}

void encTemp(struct can_frame &f) {
#if SIMULATE_TEMP
  uint16_t ph = (millis() / 100) % 200;
  lastT10 = 200 + (ph < 100 ? ph : 199 - ph);
#else
  lastT10 = (uint32_t)readAvg(A1) * 5000UL / 1024UL;
#endif
  f.data[0] = lastT10 >> 8;
  f.data[1] = lastT10 & 0xFF;
}

void encNoise(struct can_frame &f) {
  f.data[0] = 0xA5;
}

struct TxMsg {
  uint16_t id;
  uint8_t  dlc;
  uint16_t periodMs;       // free-running mode only
  uint16_t offsetMs;       // free-running mode only
  void   (*encode)(struct can_frame &f);
  uint32_t nextDue;
  uint16_t okCount, failCount;
};

void sendTx(TxMsg &m);

TxMsg txTable[] = {
  { 0x100, 3,  50,  0, encThrottle, 0, 0, 0 },
  { 0x200, 2, 100, 25, encTemp,     0, 0, 0 },
#if UNO_SEND_NOISE
  { 0x555, 1, 100, 70, encNoise,    0, 0, 0 },
#endif
};
const uint8_t N_TX = sizeof(txTable) / sizeof(txTable[0]);

void sendTx(TxMsg &m) {
  if (busOff) return;                      // never queue frames while bus-off
  struct can_frame f;
  f.can_id  = m.id;
  f.can_dlc = m.dlc;
  m.encode(f);
  if (m.id == 0x100) {                          // Day 9 fault injection on the throttle frame
    if (injSkip) { injSkip--; skippedCnt++; return; }                       // counter advanced, frame not sent
    if (injCorrupt) { injCorrupt--; corruptedCnt++; f.data[0] ^= 0x10; }   // data changed after the CRC was computed
  }
  if (mcp.sendMessage(&f) == MCP2515::ERROR_OK) m.okCount++; else m.failCount++;
}

#if UNO_SYNC_TO_CMD
struct Slot { uint16_t offsetMs; uint8_t msg; };           // msg = index into txTable
const Slot slots[] = {
  { 10, 0 }, { 35, 1 }, { 60, 0 },
#if UNO_SEND_NOISE
  { 70, 2 },
#endif
};
const uint8_t N_SLOTS = sizeof(slots) / sizeof(slots[0]);
uint32_t syncMs = 0;
uint8_t  slotMask = 0, haveSync = 0;
#endif

// ---------- Day 9: simplified UDS responder (ReadDataByIdentifier 0x22) ----------
void udsNegative(uint8_t svc, uint8_t nrc) {
  struct can_frame o;
  o.can_id = 0x7E8; o.can_dlc = 4;
  o.data[0] = 0x03; o.data[1] = 0x7F; o.data[2] = svc; o.data[3] = nrc;
  mcp.sendMessage(&o);
}

void handleUds(const struct can_frame &r) {
  udsCount++;
  if (busOff || r.can_dlc < 2) return;
  uint8_t len = r.data[0];
  uint8_t svc = r.data[1];
  if (len == 0 || len > 7 || (uint8_t)(len + 1) > r.can_dlc) return;      // not a valid single frame
  if (svc != 0x22) { udsNegative(svc, 0x11); return; }                    // serviceNotSupported
  if (len != 3)    { udsNegative(svc, 0x13); return; }                    // incorrectMessageLength

  uint16_t did = ((uint16_t)r.data[2] << 8) | r.data[3];
  struct can_frame o;
  o.can_id = 0x7E8;
  o.data[1] = 0x62; o.data[2] = r.data[2]; o.data[3] = r.data[3];
  if (did == 0x0100) {                          // temperature, 0.1 C per bit
    o.data[0] = 5; o.can_dlc = 6;
    o.data[4] = lastT10 >> 8; o.data[5] = lastT10 & 0xFF;
  } else if (did == 0x0101) {                   // throttle raw 0..255
    o.data[0] = 4; o.can_dlc = 5;
    o.data[4] = lastThr;
  } else if (did == 0x0102) {                   // uptime in seconds
    uint32_t up = millis() / 1000UL;
    o.data[0] = 7; o.can_dlc = 8;
    o.data[4] = up >> 24; o.data[5] = up >> 16; o.data[6] = up >> 8; o.data[7] = up;
  } else {
    udsNegative(svc, 0x31);                     // requestOutOfRange
    return;
  }
  mcp.sendMessage(&o);
}

void handleRx() {
  struct can_frame r;
  while (mcp.readMessage(&r) == MCP2515::ERROR_OK) {
    uint32_t t = millis();
    if (quietLogged) {
      Serial.print(F("[")); Serial.print(t); Serial.print(F(" ms] RX resumed after "));
      Serial.print(t - lastAnyRx); Serial.println(F(" ms"));
      quietLogged = 0;
    }
    lastAnyRx = t;
    if ((r.can_id & CAN_SFF_MASK) == 0x300 && r.can_dlc >= 1) {
      cmdFan  = r.data[0] & 0x01;
      cmdLamp = (r.data[0] >> 1) & 0x01;
      lastCmdMs = millis();
      cmdSeen = 1;
      cmdCount++;
#if UNO_SYNC_TO_CMD
      syncMs = lastCmdMs;      // start of a new 100 ms cycle
      slotMask = 0;
      haveSync = 1;
#endif
    } else if ((r.can_id & CAN_SFF_MASK) == 0x7DF) {
      handleUds(r);
    } else {
      rxOther++;
    }
  }
}

// ---------- CAN controller start-up (also used to recover after a failed test) ----------
void initCan() {
  mcp.reset();
  delay(100);
  mcp.setBitrate(curKbps == 50 ? CAN_50KBPS : CAN_125KBPS, MCP_8MHZ);
#if UNO_FILTERS
  // Config mode: compare all 11 ID bits. RXB0 uses mask 0 + filters 0..1, RXB1 uses mask 1 + filters 2..5.
  // Wanted: 0x300 (commands) and, for the arbitration test, the STM32 test IDs 0x250 and 0x050.
  // Unused filters repeat a wanted ID (otherwise they would accept ID 0x000).
  mcp.setFilterMask(MCP2515::MASK0, false, 0x7FF);
  mcp.setFilterMask(MCP2515::MASK1, false, 0x7FF);
  mcp.setFilter(MCP2515::RXF0, false, 0x300);
  mcp.setFilter(MCP2515::RXF1, false, ARB_STM_LOSE);
  mcp.setFilter(MCP2515::RXF2, false, ARB_STM_WIN);
  mcp.setFilter(MCP2515::RXF3, false, 0x7DF);       // diagnostic request
  mcp.setFilter(MCP2515::RXF4, false, 0x300);
  mcp.setFilter(MCP2515::RXF5, false, 0x300);
#endif
  mcp.setNormalMode();
}

// ---------- Day 7b: one controlled collision ----------
// returns: 1 = Uno won, 2 = STM32 won, 0 = my frame never completed, -1 = STM32 never answered
#if UNO_ARB_TEST
int8_t arbOnce(uint16_t &stmId, uint32_t &tTx, uint32_t &tRx) {
  struct can_frame blk, me, r;
  blk.can_id = ARB_BLK_ID;  blk.can_dlc = 8; memset(blk.data, 0, 8);    // zeros = most bit stuffing = longest frame
  me.can_id  = ARB_UNO_ID;  me.can_dlc  = 2; me.data[0] = 0xAA; me.data[1] = 0x55;

  while (mcp.readMessage(&r) == MCP2515::ERROR_OK) {}                   // throw away stale frames

  mcp.sendMessage(&blk);                      // -> TXB0, the bus is busy for about 1 ms
  digitalWrite(PIN_TRIG, HIGH);               // STM32 now queues its frame as well
  mcp.sendMessage(&me);                       // -> TXB1, waits behind the blocker

  uint32_t t0 = micros();
  tTx = 0; tRx = 0; stmId = 0;
  while ((micros() - t0) < 30000UL && !(tTx && tRx)) {
    if (!tTx && !(mcp.getStatus() & 0x10)) tTx = micros() - t0;         // TXB1 TXREQ cleared = my frame is through
    if (!tRx && mcp.readMessage(&r) == MCP2515::ERROR_OK) {
      uint16_t id = r.can_id & CAN_SFF_MASK;
      if (id == ARB_STM_LOSE || id == ARB_STM_WIN) { tRx = micros() - t0; stmId = id; }
    }
  }
  digitalWrite(PIN_TRIG, LOW);

  if (!tRx) { initCan(); return -1; }         // frame stuck in a TX buffer: reset the controller
  if (!tTx) { initCan(); return 0; }
  return (tTx < tRx) ? 1 : 2;                 // whoever finished first won the arbitration
}

void arbCommand(char c) {
  uint16_t stmId; uint32_t tTx, tRx;
  if (c == 'a') {
    int8_t w = arbOnce(stmId, tTx, tRx);
    Serial.print(F("ARB: Uno 0x150 done at ")); Serial.print(tTx);
    Serial.print(F(" us, STM32 0x")); Serial.print(stmId, HEX);
    Serial.print(F(" received at ")); Serial.print(tRx);
    Serial.print(F(" us -> "));
    if (w == 1)       Serial.println(F("UNO won"));
    else if (w == 2)  Serial.println(F("STM32 won"));
    else if (w == 0)  Serial.println(F("my frame did not complete (timeout)"));
    else              Serial.println(F("STM32 silent: press key 6 on the STM32, check wire D3 -> PD0"));
  } else if (c == 'r') {
    uint8_t unoW = 0, stmW = 0, to = 0, silent = 0, unexpected = 0;
    uint16_t lastId = 0;
    for (uint8_t i = 0; i < 20; i++) {
      int8_t w = arbOnce(stmId, tTx, tRx);
      if (w == 1) { unoW++; lastId = stmId; if (!(ARB_UNO_ID < stmId)) unexpected++; }
      else if (w == 2) { stmW++; lastId = stmId; if (ARB_UNO_ID < stmId) unexpected++; }
      else if (w == 0) to++;
      else silent++;
      delay(150);
    }
    Serial.print(F("ARB x20: stmId=0x")); Serial.print(lastId, HEX);
    Serial.print(F(" uno_won=")); Serial.print(unoW);
    Serial.print(F(" stm_won=")); Serial.print(stmW);
    Serial.print(F(" wrong_winner=")); Serial.print(unexpected);
    Serial.print(F(" timeout=")); Serial.print(to);
    Serial.print(F(" silent=")); Serial.print(silent);
    Serial.print(F(" | TEC=")); Serial.print(mcp.errorCountTX());
    Serial.print(F(" REC=")); Serial.println(mcp.errorCountRX());
  }
}
#endif

// ---------- Day 8: error flags, counters, bus-off recovery ----------
void printFlags(uint8_t e) {
  Serial.print(F("EFLG=0x")); Serial.print(e, HEX); Serial.print(F(" ["));
  if (e & 0x01) Serial.print(F("EWARN "));
  if (e & 0x02) Serial.print(F("RXWAR "));
  if (e & 0x04) Serial.print(F("TXWAR "));
  if (e & 0x08) Serial.print(F("RXEP "));
  if (e & 0x10) Serial.print(F("TXEP "));
  if (e & 0x20) Serial.print(F("TXBO "));
  if (e & 0x40) Serial.print(F("RX0OVR "));
  if (e & 0x80) Serial.print(F("RX1OVR "));
  Serial.print(F("] TEC=")); Serial.print(mcp.errorCountTX());
  Serial.print(F(" REC=")); Serial.println(mcp.errorCountRX());
}

void unoDiag() {
  static uint32_t next = 0;
  uint32_t now = millis();
  if ((int32_t)(now - next) < 0) return;
  next = now + 50;

  uint8_t e = mcp.getErrorFlags();
  if (e & 0xC0) mcp.clearRXnOVRFlags();                     // overflow flags are sticky: clear only EFLG bits (clearRXnOVR() would also wipe CANINTF)
  // ---- RX watchdog (any frame, any ID) ----
  uint32_t quiet = now - lastAnyRx;
  if (quiet >= RX_QUIET_LOG_MS && !quietLogged) {
    quietLogged = 1; quietCount++;
    Serial.print(F("[")); Serial.print(now); Serial.print(F(" ms] RX QUIET ")); Serial.print(quiet);
    Serial.print(F(" ms: ST=0x")); Serial.print(mcp.getStatus(), HEX);
    Serial.print(F(" IF=0x"));     Serial.print(mcp.getInterrupts(), HEX);
    Serial.print(F(" IE=0x"));     Serial.print(mcp.getInterruptMask(), HEX);
    Serial.print(F(" "));          printFlags(e);
  }
  if (quiet >= RX_WATCHDOG_MS) {
    wdCount++;
    Serial.print(F("[")); Serial.print(now); Serial.println(F(" ms] RX WATCHDOG: controller re-init"));
    initCan();
    lastAnyRx = millis();
    quietLogged = 0;
  }

  uint8_t st = e & 0x3F;
  if (st != lastEflg) {                                     // log every change of the error state
    Serial.print(F("[")); Serial.print(now); Serial.print(F(" ms] EVT ")); printFlags(e);
    lastEflg = st;
  }
  if (e & 0x20) {                                           // TXBO = bus-off
    if (!busOff) {
      busOff = 1; boSince = now; boCount++;
      Serial.print(F("[")); Serial.print(now); Serial.println(F(" ms] BUS-OFF: TX stopped, waiting for recovery"));
    } else if ((now - boSince) >= BUSOFF_HARD_MS) {
      hardCount++;
      Serial.print(F("[")); Serial.print(now); Serial.println(F(" ms] HARD RECOVERY: controller reset"));
      initCan();
      boSince = now;
    }
  } else if (busOff) {
    busOff = 0; recoverCount++;
    Serial.print(F("[")); Serial.print(now); Serial.print(F(" ms] bus-off RECOVERED after "));
    Serial.print(now - boSince); Serial.println(F(" ms"));
  }
}

void latencyTestCommand() {
  latencyTestActive = 1;

  // Alternate across the STM32 threshold (127)
  latencyTestValue = (lastThr > 127) ? 0 : 255;

  // Trigger STM32 first, while it still has the old throttle state
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(100);
  digitalWrite(PIN_TRIG, LOW);

  // Now transmit the new throttle value with valid counter and CRC
  struct can_frame f;
  f.can_id = 0x100;
  f.can_dlc = 3;
  encThrottle(f);

  if (mcp.sendMessage(&f) == MCP2515::ERROR_OK) {
    Serial.print(F("LATENCY TEST: throttle -> "));
    Serial.println(latencyTestValue);
  } else {
    Serial.println(F("LATENCY TEST: CAN transmit failed"));
  } 
}

void setup() {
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
  for (uint8_t i = 0; i < N_TX; i++) txTable[i].nextDue = t0 + txTable[i].offsetMs;
  Serial.print("=== UNO NODE ");
  Serial.print(BITRATE_KBPS);
  Serial.print("k, ");
  Serial.print(UNO_SYNC_TO_CMD ? "slot schedule, " : "free-running, ");
  Serial.println(UNO_FILTERS ? "filters 0x300/0x250/0x050, arb test: 'a' 'r' ===" : "no filters ===");
}

void loop() {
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

  // ---- transmit ----
#if UNO_SEND_PERIODIC
#if UNO_SYNC_TO_CMD
  if (haveSync) {
    uint32_t age = now - syncMs;
    if (age < SYNC_VALID_MS) {
      for (uint8_t i = 0; i < N_SLOTS; i++) {
        if (!(slotMask & (1 << i)) && age >= slots[i].offsetMs) {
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
      if ((int32_t)(now - m.nextDue) >= 0) m.nextDue = now + m.periodMs;
      sendTx(m);
    }
  }
#endif
#endif

  // ---- outputs, with fail-safe ----
  uint8_t alive = cmdSeen && ((uint32_t)(millis() - lastCmdMs) < CMD_TIMEOUT_MS);
  digitalWrite(PIN_FAN,  (alive && cmdFan)  ? HIGH : LOW);
  digitalWrite(PIN_LAMP, (alive && cmdLamp) ? HIGH : LOW);

  // ---- status line twice a second ----
  static uint32_t nextPrint = 0;
  if ((int32_t)(now - nextPrint) >= 0) {
    nextPrint = now + 500;
    char buf[240];
    uint16_t noiseOk = 0;
#if UNO_SEND_NOISE
    noiseOk = txTable[2].okCount;
#endif
    snprintf(buf, sizeof(buf), "thr=%u t10=%u | fan=%u lamp=%u cmd=%u%s other=%u | 100 ok=%u fail=%u | 200 ok=%u fail=%u | 555 sent=%u | EFLG=0x%02X bo=%u q=%u wd=%u ST=%02X IF=%02X IE=%02X | TEC=%u REC=%u",
             lastThr, lastT10, alive && cmdFan, alive && cmdLamp, cmdCount, alive ? "" : "(timeout)", rxOther,
             txTable[0].okCount, txTable[0].failCount, txTable[1].okCount, txTable[1].failCount,
             noiseOk, mcp.getErrorFlags(), boCount, quietCount, wdCount,
             mcp.getStatus(), mcp.getInterrupts(), mcp.getInterruptMask(), mcp.errorCountTX(), mcp.errorCountRX());
    Serial.println(buf);
  }
}