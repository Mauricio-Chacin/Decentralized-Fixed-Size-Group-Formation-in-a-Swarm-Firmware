#include "DW3000.h"

/*
   BU04 simple frame receiver (no STS, plain frame). Pair with dw3000_tx.
   Do NOT call enablePDoA() here: init() leaves STS off, so the receiver never waits for an STS.
*/

#define RX_WINDOW_MS 1000

void setup()
{
  Serial.begin(115200);
  DW3000.begin();
  DW3000.hardReset();
  delay(200);

  if (!DW3000.checkSPI())
  {
    Serial.println("[ERROR] Could not establish SPI Connection to DW3000! Check DEV_ID (expect 0xDECA0312 on BU04).");
    while (true) delay(1000);
  }
  while (!DW3000.checkForIDLE())
  {
    Serial.println("[ERROR] IDLE1 FAILED\r");
    delay(1000);
  }
  DW3000.softReset();
  delay(200);
  if (!DW3000.checkForIDLE())
  {
    Serial.println("[ERROR] IDLE2 FAILED\r");
    while (true) delay(1000);
  }

  DW3000.init();
  DW3000.setupGPIO();
  DW3000.clearSystemStatus();
  Serial.println("> RX example <\n");
}

void loop()
{
  DW3000.forceTRXOff();
  DW3000.clearSystemStatus();
  DW3000.standardRX();

  int status = 0;
  uint32_t t0 = millis();
  while (!(status = DW3000.receivedFrameSucc())) {
    if (millis() - t0 > RX_WINDOW_MS) break;
  }

  if (status == 1) {
    uint32_t w = DW3000.read(RX_BUFFER_0_REG, 0x00);
    Serial.print("frame: mode=");
    Serial.print((int)(w & 0x7));
    Serial.print(" sender=");
    Serial.print((int)((w >> 8) & 0xFF));
    Serial.print(" dest=");
    Serial.print((int)((w >> 16) & 0xFF));
    Serial.print(" counter=");
    Serial.println((int)((w >> 24) & 0xFF));
  } else if (status == 2) {
    Serial.println("[WARNING] receive error");
  } else {
    Serial.println("[INFO] no frame in window");
  }
}