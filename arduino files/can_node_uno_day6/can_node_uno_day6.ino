// Uno node, 125 kbps, 8 MHz MCP2515.
//  TX 0x100  throttle (pot A0) + alive counter     nominal every 50 ms
//  TX 0x200  temperature, 0.1 C/bit, big-endian    nominal every 100 ms
//  TX 0x555  test frame ("noise"), once per cycle   -> the STM32 filters should drop it
//  RX 0x300  command from the STM32: B0 bit0 = fan, bit1 = lamp (1 = on), B1 = alive counter
// Outputs: D4 LED = fan, D5 LED = lamp. Fail-safe: both go off if no 0x300 arrives for 500 ms.
//
// UNO_FILTERS = 1: the MCP2515 hardware accepts ONLY ID 0x300; anything else is dropped before it reaches the Uno.
// UNO_SYNC_TO_CMD = 1: transmit only in fixed slots after each received 0x300
//   (+10 ms 0x100, +35 ms 0x200, +60 ms 0x100, +70 ms 0x555), so it never transmits together with the STM32.
#include <SPI.h>
#include <mcp2515.h>
#include <stdio.h>

#define BITRATE_KBPS       125     // 50 or 125. Both nodes MUST use the same value.
#define UNO_SEND_PERIODIC  1       // 0 = receive-only test (no sensor frames)
#define UNO_SYNC_TO_CMD    1       // 1 = slot schedule after each 0x300, 0 = free-running timer
#define UNO_FILTERS        1       // 1 = accept only 0x300, 0 = accept every ID
#define UNO_SEND_NOISE     1       // 1 = also send a 0x555 test frame every cycle
#define SIMULATE_TEMP      1       // 1 = ramp 20.0..29.9 C (no sensor needed), 0 = real LM35 on A1

const uint8_t  PIN_FAN  = 4;
const uint8_t  PIN_LAMP = 5;
const uint16_t CMD_TIMEOUT_MS = 500;
const uint16_t SYNC_VALID_MS  = 300;

MCP2515 mcp(10);

uint8_t  lastThr = 0;
uint16_t lastT10 = 0;
uint8_t  thrAlive = 0;

uint8_t  cmdFan = 0, cmdLamp = 0, cmdSeen = 0;
uint32_t lastCmdMs = 0;
uint16_t cmdCount = 0;
uint16_t rxOther = 0;              // frames with an ID other than 0x300 that reached the Uno

uint16_t readAvg(uint8_t pin) {
  uint32_t s = 0;
  for (uint8_t i = 0; i < 4; i++) s += analogRead(pin);
  return s / 4;
}

void encThrottle(struct can_frame &f) {
  lastThr = readAvg(A0) >> 2;
  f.data[0] = lastThr;
  f.data[1] = thrAlive++;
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
  { 0x100, 2,  50,  0, encThrottle, 0, 0, 0 },
  { 0x200, 2, 100, 25, encTemp,     0, 0, 0 },
#if UNO_SEND_NOISE
  { 0x555, 1, 100, 70, encNoise,    0, 0, 0 },
#endif
};
const uint8_t N_TX = sizeof(txTable) / sizeof(txTable[0]);

void sendTx(TxMsg &m) {
  struct can_frame f;
  f.can_id  = m.id;
  f.can_dlc = m.dlc;
  m.encode(f);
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

void handleRx() {
  struct can_frame r;
  while (mcp.readMessage(&r) == MCP2515::ERROR_OK) {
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
    } else {
      rxOther++;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_FAN, OUTPUT);
  pinMode(PIN_LAMP, OUTPUT);
  digitalWrite(PIN_FAN, LOW);
  digitalWrite(PIN_LAMP, LOW);
  delay(500);
  mcp.reset();
  delay(100);
  mcp.setBitrate(BITRATE_KBPS == 50 ? CAN_50KBPS : CAN_125KBPS, MCP_8MHZ);
#if UNO_FILTERS
  // Config mode: compare all 11 ID bits against the six filters, all set to 0x300.
  mcp.setFilterMask(MCP2515::MASK0, false, 0x7FF);
  mcp.setFilterMask(MCP2515::MASK1, false, 0x7FF);
  mcp.setFilter(MCP2515::RXF0, false, 0x300);
  mcp.setFilter(MCP2515::RXF1, false, 0x300);
  mcp.setFilter(MCP2515::RXF2, false, 0x300);
  mcp.setFilter(MCP2515::RXF3, false, 0x300);
  mcp.setFilter(MCP2515::RXF4, false, 0x300);
  mcp.setFilter(MCP2515::RXF5, false, 0x300);
#endif
  mcp.setNormalMode();
  uint32_t t0 = millis();
  for (uint8_t i = 0; i < N_TX; i++) txTable[i].nextDue = t0 + txTable[i].offsetMs;
  Serial.print("=== UNO NODE ");
  Serial.print(BITRATE_KBPS);
  Serial.print("k, ");
  Serial.print(UNO_SYNC_TO_CMD ? "slot schedule, " : "free-running, ");
  Serial.println(UNO_FILTERS ? "filter 0x300 only ===" : "no filters ===");
}

void loop() {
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
    char buf[150];
    uint16_t noiseOk = 0;
#if UNO_SEND_NOISE
    noiseOk = txTable[2].okCount;
#endif
    snprintf(buf, sizeof(buf), "thr=%u t10=%u | fan=%u lamp=%u cmd=%u%s other=%u | 100 ok=%u fail=%u | 200 ok=%u fail=%u | 555 sent=%u | TEC=%u REC=%u",
             lastThr, lastT10, alive && cmdFan, alive && cmdLamp, cmdCount, alive ? "" : "(timeout)", rxOther,
             txTable[0].okCount, txTable[0].failCount, txTable[1].okCount, txTable[1].failCount,
             noiseOk, mcp.errorCountTX(), mcp.errorCountRX());
    Serial.println(buf);
  }
}