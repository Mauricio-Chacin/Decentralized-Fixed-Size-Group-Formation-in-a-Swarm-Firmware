#include "DW3000.h"

/*
   BU04 (STM32F103 + DW3000) port of dw3000_doublesided_ranging_ping  -- INITIATOR / ANCHOR

   Run dw3000_doublesided_ranging_pong on the other board.

   Approach based on the application note APS011 ("SOURCES OF ERROR IN DW1000 BASED
   TWO-WAY RANGING (TWR) SCHEMES"), chapter 2.4 figure 6.

   Port changes vs. the ESP32 version:
    - Baud rate 115200 (was 2000000). Output is only printed after the exchange is finished.
    - Timestamps are uint64_t, intervals are uint32_t and computed with DW3000.tsDiff() (40-bit wrap-safe).
      The old "int t_roundA = rx - tx" overflowed above 33 ms and broke across the 17.2 s counter wrap.
    - Every wait has a timeout; a lost frame no longer freezes the state machine.
    - while(100) -> while(true) with a delay.
    - Library chatter is switched off while ranging (LIB_VERBOSE).
*/

#define ROUND_DELAY 500 // Delay in milliseconds that the chip waits between PING requests
#define RX_TIMEOUT_MS 50 // max time to wait for an answer from the pong board
#define LIB_VERBOSE 0 // 1 = library prints init / debug lines

static int rx_status; // Variable to store the current status of the receiver operation

/*
   valid stages:
   0 - default stage; starts ranging
   1 - ranging sent; awaiting response
   2 - response received; sending second range
   3 - second ranging sent; awaiting final answer
   4 - final answer received
*/
static int curr_stage = 0;

static uint32_t t_roundA = 0;
static uint32_t t_replyA = 0;

static uint64_t rx = 0;
static uint64_t tx = 0;

static int clock_offset = 0;

static int ranging_time = 0;

static float distance = 0;

static uint32_t stage_start_ms = 0;

static void abortRound(const char *why)
{
  DW3000.forceTRXOff();
  DW3000.clearSystemStatus();
  Serial.println(why);
  curr_stage = 0;
  delay(ROUND_DELAY);
}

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

  Serial.println("> double-sided PING with timestamp example <\n");
  Serial.println("[INFO] Setup is finished.");

  DW3000.clearSystemStatus();
  DW3000.setVerbose(LIB_VERBOSE);
}

void loop()
{
  switch (curr_stage) {
    case 0:  // Start ranging.
      t_roundA = 0;
      t_replyA = 0;

      DW3000.ds_sendFrame(1);
      tx = DW3000.readTXTimestamp();
      stage_start_ms = millis();

      curr_stage = 1;
      break;
    case 1:  // Await first response.
      rx_status = DW3000.receivedFrameSucc();
      if (rx_status == 1) { // frame received
        DW3000.clearSystemStatus();
        if (DW3000.ds_isErrorFrame()) {
          abortRound("[WARNING] Error frame detected! Reverting back to stage 0.");
        } else if (DW3000.ds_getStage() != 2) {
          DW3000.ds_sendErrorFrame();
          curr_stage = 0;
        } else {
          curr_stage = 2;
        }
      } else if (rx_status == 2) { // receiver error
        abortRound("[ERROR] Receiver Error occured! Aborting event.");
      } else if (millis() - stage_start_ms > RX_TIMEOUT_MS) {
        abortRound("[WARNING] No answer from pong (stage 1). Retrying.");
      }
      break;
    case 2:  // Response received. Send second ranging.
      rx = DW3000.readRXTimestamp();

      DW3000.ds_sendFrame(3);
      t_roundA = (uint32_t)DW3000.tsDiff(rx, tx);

      tx = DW3000.readTXTimestamp();
      t_replyA = (uint32_t)DW3000.tsDiff(tx, rx);
      stage_start_ms = millis();

      curr_stage = 3;
      break;
    case 3:  // Await second response.
      rx_status = DW3000.receivedFrameSucc();
      if (rx_status == 1) {
        clock_offset = DW3000.getRawClockOffset();
        DW3000.clearSystemStatus();
        if (DW3000.ds_isErrorFrame() || DW3000.ds_getStage() != 4) {
          abortRound("[WARNING] Error / unexpected frame detected! Reverting back to stage 0.");
        } else {
          curr_stage = 4;
        }
      } else if (rx_status == 2) {
        abortRound("[ERROR] Receiver Error occured! Aborting event.");
      } else if (millis() - stage_start_ms > RX_TIMEOUT_MS) {
        abortRound("[WARNING] No final answer from pong (stage 3). Retrying.");
      }
      break;
    case 4:  // Response received. Calculating results.
    {
      uint32_t t_roundB = DW3000.read(RX_BUFFER_0_REG, 0x04);
      uint32_t t_replyB = DW3000.read(RX_BUFFER_0_REG, 0x08);

      ranging_time = DW3000.ds_processRTInfo(t_roundA, t_replyA, t_roundB, t_replyB, clock_offset);
      distance = DW3000.convertToCM(ranging_time);

      DW3000.printDouble(distance, 100, false); // 100 equals to 2 decimal places, 1000 to 3, 10000 to 4...
      Serial.println("cm");

      curr_stage = 0;

      delay(ROUND_DELAY);
      break;
    }
    default:
      Serial.print("[ERROR] Entered unknown stage (");
      Serial.print(curr_stage);
      Serial.println("). Reverting back to stage 0");

      curr_stage = 0;
      break;
  }
}