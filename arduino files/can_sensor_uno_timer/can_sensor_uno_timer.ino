// Uno sensor node, 125 kbps, 8 MHz MCP2515. Periodic TX driven by the millis() timer, no delay().
//
// TX message database
//  ID     DLC  Signals                                              Cycle
//  0x100  2    B0 throttle 0..255 (0.392 %/bit), B1 alive counter   50 ms
//  0x200  2    B0..B1 temperature, 0.1 C/bit, big-endian            100 ms
#include <SPI.h>
#include <mcp2515.h>
#include <stdio.h>

MCP2515 mcp(10);

uint8_t  lastThr = 0;
uint16_t lastT10 = 0;
uint8_t  thrAlive = 0;
uint16_t lastRawA1 = 0;

uint16_t readAvg(uint8_t pin) {              // average of 4 reads, less noise
  uint32_t s = 0;
  for (uint8_t i = 0; i < 4; i++) s += analogRead(pin);
  return s / 4;
}

void encThrottle(struct can_frame &f) {
  lastThr = readAvg(A0) >> 2;                // 10-bit -> 8-bit
  f.data[0] = lastThr;
  f.data[1] = thrAlive++;                    // alive counter, wraps at 255
}

void encTemp(struct can_frame &f) {
  uint16_t ph = (millis() / 100) % 200;            // 0..199
  lastT10 = 200 + (ph < 100 ? ph : 199 - ph);      // 200..299 = 20.0..29.9 C
  f.data[0] = lastT10 >> 8;
  f.data[1] = lastT10 & 0xFF;
}

struct TxMsg {
  uint16_t id;
  uint8_t  dlc;
  uint16_t periodMs;
  uint16_t offsetMs;                         // first-send offset so frames never go out together
  void   (*encode)(struct can_frame &f);
  uint32_t nextDue;
  uint16_t okCount, failCount;
};

TxMsg txTable[] = {
  { 0x100, 2,  50,  0, encThrottle, 0, 0, 0 },
  { 0x200, 2, 100, 25, encTemp,     0, 0, 0 },
};
const uint8_t N_TX = sizeof(txTable) / sizeof(txTable[0]);

void setup() {
  Serial.begin(115200);
  delay(500);
  mcp.reset();
  delay(100);
  mcp.setBitrate(CAN_125KBPS, MCP_8MHZ);
  mcp.setNormalMode();
  uint32_t t0 = millis();
  for (uint8_t i = 0; i < N_TX; i++) txTable[i].nextDue = t0 + txTable[i].offsetMs;
  Serial.println("=== UNO SENSOR NODE (timer) 125k ===");
}

void loop() {
  uint32_t now = millis();

  for (uint8_t i = 0; i < N_TX; i++) {
    TxMsg &m = txTable[i];
    if ((int32_t)(now - m.nextDue) >= 0) {
      m.nextDue += m.periodMs;                              // fixed schedule, no drift
      if ((int32_t)(now - m.nextDue) >= 0) m.nextDue = now + m.periodMs;   // fell behind: skip, no burst
      struct can_frame f;
      f.can_id  = m.id;
      f.can_dlc = m.dlc;
      m.encode(f);
      if (mcp.sendMessage(&f) == MCP2515::ERROR_OK) m.okCount++; else m.failCount++;
    }
  }

  static uint32_t nextPrint = 0;
  if ((int32_t)(now - nextPrint) >= 0) {
    nextPrint = now + 500;
    char buf[100];
    snprintf(buf, sizeof(buf), "thr=%u t10=%u | 100 ok=%u fail=%u | 200 ok=%u fail=%u | TEC=%u REC=%u",
             lastThr, lastT10, txTable[0].okCount, txTable[0].failCount,
             txTable[1].okCount, txTable[1].failCount, mcp.errorCountTX(), mcp.errorCountRX());
    Serial.println(buf);
  }
}