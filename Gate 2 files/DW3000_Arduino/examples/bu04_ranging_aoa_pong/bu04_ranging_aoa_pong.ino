#include "DW3000.h"

/*
   BU04 double-sided ranging + AoA pong  -- RESPONDER / TAG

   Answers the ping board (dw3000_doublesided_ranging_ping / bu04_ranging_aoa_ping).
   Protocol (frame stage numbers, see ds_sendFrame / ds_getStage):
     A -> B  stage 1   ranging request            (B stores rx1)
     B -> A  stage 2   response, B stores tx2     (B: t_replyB = tx2 - rx1)
     A -> B  stage 3   second ranging             (B stores rx3, t_roundB = rx3 - tx2)
     B -> A  stage 4   t_roundB + t_replyB        (ds_sendRTInfo, 12 byte payload)
   Board A computes the distance with ds_processRTInfo(); this board prints nothing during
   the exchange. Must run enablePDoA(), otherwise the ping board reports angle=invalid.
   Baud rate 115200.
*/

#define RX_TIMEOUT_MS 50 // max time to wait for the second ranging frame after answering
#define LIB_VERBOSE 0 // 1 = library prints init / debug lines

static int rx_status;

/*
   valid stages:
   0 - (re)arm receiver
   1 - waiting for ranging request (stage 1 frame)
   2 - response sent; waiting for second ranging (stage 3 frame)
*/
static int curr_stage = 0;

static uint64_t rx1 = 0;
static uint64_t tx2 = 0;
static uint64_t rx3 = 0;
static uint32_t t_roundB = 0;
static uint32_t t_replyB = 0;
static uint32_t stage_start_ms = 0;
static uint32_t exchanges = 0;

void setup()
{
  Serial.begin(115200); // 115200 is plenty: nothing is printed between RX and the reply
  DW3000.begin(); // SPI1 (PA5/PA6/PA7), CS=PA4, RST=PA0, WAKEUP=PB0, 2.25 MHz until the PLL locks
  DW3000.hardReset(); // hard reset in case that the chip wasn't disconnected from power
  delay(200); // Wait for DW3000 chip to wake up

  if (!DW3000.checkSPI())
  {
    Serial.println("[ERROR] Could not establish SPI Connection to DW3000! Check DEV_ID (expect 0xDECA0312 on BU04).");
    while (true) delay(1000);
  }

  while (!DW3000.checkForIDLE()) // Make sure that chip is in IDLE before continuing
  {
    Serial.println("[ERROR] IDLE1 FAILED\r");
    delay(1000);
  }

  DW3000.softReset();
  delay(200); // Wait for DW3000 chip to wake up

  if (!DW3000.checkForIDLE())
  {
    Serial.println("[ERROR] IDLE2 FAILED\r");
    while (true) delay(1000);
  }

  DW3000.init(); // Initialize chip (write default values, calibration, etc.); switches SPI to 18 MHz after PLL lock
  DW3000.setupGPIO(); // Setup the DW3000s GPIO pins for use of LEDs
  DW3000.configureAsTX(); // Configure basic settings for frame transmitting

  DW3000.enablePDoA(); // the pong frames must carry an STS so the ping board can measure PDoA
  Serial.println("> double-sided PONG <\n");
  Serial.println("[INFO] Setup is finished.");

  DW3000.clearSystemStatus();
  DW3000.setVerbose(LIB_VERBOSE);
}

void loop()
{
  switch (curr_stage) {
    case 0:  // Arm the receiver. forceTRXOff first: after ds_sendRTInfo the chip is already in RX.
      DW3000.forceTRXOff();
      DW3000.clearSystemStatus();
      DW3000.standardRX();
      curr_stage = 1;
      break;
    case 1:  // Await ranging request.
      rx_status = DW3000.receivedFrameSucc();
      if (rx_status == 1) {
        rx1 = DW3000.readRXTimestamp();
        if (DW3000.ds_isErrorFrame() || DW3000.ds_getStage() != 1) {
          curr_stage = 0;
          break;
        }
        DW3000.clearSystemStatus();
        DW3000.ds_sendFrame(2); // TX then instantly RX; returns once the frame is on air
        tx2 = DW3000.readTXTimestamp();
        t_replyB = (uint32_t)DW3000.tsDiff(tx2, rx1);
        stage_start_ms = millis();
        curr_stage = 2;
      } else if (rx_status == 2) {
        curr_stage = 0;
      }
      break;
    case 2:  // Await second ranging, then send the round trip info.
      rx_status = DW3000.receivedFrameSucc();
      if (rx_status == 1) {
        rx3 = DW3000.readRXTimestamp();
        bool ok = !DW3000.ds_isErrorFrame() && DW3000.ds_getStage() == 3;
        DW3000.clearSystemStatus();
        if (!ok) {
          curr_stage = 0;
          break;
        }
        t_roundB = (uint32_t)DW3000.tsDiff(rx3, tx2);
        DW3000.ds_sendRTInfo(t_roundB, t_replyB);
        exchanges++;
        if ((exchanges % 20) == 0) { // exchange is finished, printing is safe now
          Serial.print("[INFO] exchanges answered: ");
          Serial.println(exchanges);
        }
        curr_stage = 0;
      } else if (rx_status == 2 || (millis() - stage_start_ms) > RX_TIMEOUT_MS) {
        curr_stage = 0;
      }
      break;
    default:
      curr_stage = 0;
      break;
  }
}