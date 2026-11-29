// Uno sensor node, 125 kbps, 8 MHz MCP2515.
// 0x100: throttle (pot on A0), 1 byte 0..255
// 0x101: temperature (LM35 on A1), 2 bytes big-endian, tenths of a degree C
#include <SPI.h>
#include <mcp2515.h>
#include <stdio.h>

MCP2515 mcp(10);
struct can_frame fThr, fTemp;
uint8_t cycle = 0;

uint16_t readAvg(uint8_t pin) {          // average of 8 reads, less noise
  uint32_t s = 0;
  for (uint8_t i = 0; i < 8; i++) s += analogRead(pin);
  return s / 8;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  mcp.reset();
  delay(100);
  mcp.setBitrate(CAN_125KBPS, MCP_8MHZ);
  mcp.setNormalMode();
  fThr.can_id = 0x100;  fThr.can_dlc = 1;
  fTemp.can_id = 0x101; fTemp.can_dlc = 2;
  Serial.println("=== UNO SENSOR NODE 125k ===");
}

void loop() {
  uint8_t  thr = readAvg(A0) >> 2;                     // 0..255
  uint16_t t10 = (uint32_t)readAvg(A1) * 5000UL / 1024UL;  // LM35: 10 mV/C -> mV = tenths of C

  fThr.data[0] = thr;
  fTemp.data[0] = t10 >> 8;
  fTemp.data[1] = t10 & 0xFF;

  MCP2515::ERROR e1 = mcp.sendMessage(&fThr);
  delay(20);                                           // let the STM32 read the first frame
  MCP2515::ERROR e2 = mcp.sendMessage(&fTemp);
  delay(80);

  if (++cycle >= 5) {                                  // print twice a second
    cycle = 0;
    char buf[80];
    snprintf(buf, sizeof(buf), "thr=%u temp10=%u send=%d/%d TEC=%u REC=%u",
             thr, t10, (int)e1, (int)e2, mcp.errorCountTX(), mcp.errorCountRX());
    Serial.println(buf);
  }
}