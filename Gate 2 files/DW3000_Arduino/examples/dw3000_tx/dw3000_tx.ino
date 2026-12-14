#include "DW3000.h"

/*
   BU04 simple frame transmitter (no STS, plain frame). Pair with dw3000_rx.

   Payload (4 bytes, library layout): byte0 = mode (0 = standard), byte1 = sender ID,
   byte2 = destination ID, byte3 = rolling counter.
*/

#define TX_INTERVAL_MS 500

static uint8_t counter = 0;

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
  DW3000.configureAsTX();
  DW3000.setSenderID(1);
  DW3000.setDestinationID(2);
  DW3000.clearSystemStatus();
  Serial.println("> TX example <\n");
}

void loop()
{
  uint32_t payload = 0x00UL                       // byte0: mode 0 (standard)
                   | ((uint32_t)1 << 8)           // byte1: sender
                   | ((uint32_t)2 << 16)          // byte2: destination
                   | ((uint32_t)counter << 24);   // byte3: counter

  DW3000.write(TX_BUFFER_REG, 0x00, payload, 4);
  DW3000.setFrameLength(4);
  DW3000.standardTX();

  uint32_t t0 = millis();
  while (!DW3000.sentFrameSucc()) {
    if (millis() - t0 > 20) {
      Serial.println("[ERROR] TX did not complete");
      DW3000.forceTRXOff();
      break;
    }
  }
  DW3000.clearSystemStatus();

  Serial.print("sent frame #");
  Serial.println((int)counter);
  counter++;
  delay(TX_INTERVAL_MS);
}