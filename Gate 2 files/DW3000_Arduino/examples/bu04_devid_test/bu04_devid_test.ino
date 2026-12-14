// BU04 bring-up: SPI1 + DEV_ID check. Expect 0xDECA0312 (DW3120/DW3220, BU04) or 0xDECA0302.
// Board: Generic STM32F103C series, STM32duino. Serial = USART1 (PA9/PA10) on the BU04 header.
#include "SPI.h"
#include "DW3000.h"

#ifndef IRAM_ATTR
#define IRAM_ATTR            // ESP32-only attribute, meaningless on STM32
#endif

void setup() {
  Serial.begin(115200);
  delay(500);
  DW3000.begin();            // sets MOSI/MISO/SCLK = PA7/PA6/PA5, CS = PA4 (software), RST = PA0, WAKEUP = PB0 low, IRQ = PB5
  DW3000.hardReset();
  delay(5);
  uint32_t id = DW3000.readDevID();
  Serial.print("DEV_ID = 0x"); Serial.println(id, HEX);
  Serial.println(DW3000.checkSPI() ? "SPI OK" : "SPI FAIL");
  Serial.println(DW3000.isPDoACapable() ? "dual-port (PDoA capable)" : "single-port");
}

void loop() {}