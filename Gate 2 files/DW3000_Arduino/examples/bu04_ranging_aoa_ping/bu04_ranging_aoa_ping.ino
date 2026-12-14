#include "DW3000.h"

/*
   BU04 double-sided ranging + Angle of Arrival (INITIATOR / ANCHOR side)

   This board measures BOTH the distance and the angle of the other board
   (run bu04_ranging_aoa_pong on it). Mount this board in a fixed orientation:
   0 degrees = straight out from the board, perpendicular to the line between its two antennas.

   Output per round:  dist=..cm  angle=..deg  x=..cm  y=..cm
     x = sideways offset (+ = side where the angle is positive), y = forward distance

   Based on dw3000_doublesided_ranging_ping. Baud rate 115200.

   Port changes vs. the previous version: uint64_t timestamps + tsDiff(), uint32_t intervals,
   stage timeouts, no printing between RX and TX, while(true) instead of while(100).
*/

#define ANTENNA_SPACING_MM 23.1f  // centre-to-centre distance of the BU04 antennas, measure it
#define PDOA_OFFSET_RAD 0.0f      // from bu04_aoa_test calibration ('c')
#define INVERT_ANGLE false        // set true if left/right are swapped

// Linear distance correction from your calibration (corrected = A * raw + B). 0 to disable.
#define APPLY_DISTANCE_CORRECTION 1
#define DIST_CORR_A 0.9409f
#define DIST_CORR_B 10.06f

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

// PDoA of the two frames received from the pong board, averaged as unit vectors
static float pdoa_sin = 0;
static float pdoa_cos = 0;
static int pdoa_count = 0;

void collectPDoA() { // call after a frame was received, before clearSystemStatus()
  float p;
  if (DW3000.readPDoA(p)) {
    pdoa_sin += sinf(p);
    pdoa_cos += cosf(p);
    pdoa_count++;
  }
}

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

  DW3000.enablePDoA(); // STS + PDoA, the pong board must do the same
  DW3000.setAntennaSpacing(ANTENNA_SPACING_MM);
  DW3000.setPDoAOffset(PDOA_OFFSET_RAD);
  DW3000.setAoAInverted(INVERT_ANGLE);

  Serial.println("> BU04 double-sided PING + AoA <\n");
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
      pdoa_sin = 0;
      pdoa_cos = 0;
      pdoa_count = 0;

      DW3000.ds_sendFrame(1);
      tx = DW3000.readTXTimestamp();
      stage_start_ms = millis();

      curr_stage = 1;
      break;
    case 1:  // Await first response.
      rx_status = DW3000.receivedFrameSucc();
      if (rx_status == 1) { // frame received
        collectPDoA(); // must happen before clearSystemStatus()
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
        collectPDoA();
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

      if (APPLY_DISTANCE_CORRECTION) distance = DIST_CORR_A * distance + DIST_CORR_B;

      Serial.print("dist=");
      Serial.print(distance, 1);
      Serial.print("cm");

      if (pdoa_count > 0) {
        float angle = DW3000.pdoaToAoA(atan2f(pdoa_sin, pdoa_cos));
        float rad = angle * PI / 180.0f;
        Serial.print("  angle=");
        Serial.print(angle, 1);
        Serial.print("deg  x=");
        Serial.print(distance * sinf(rad), 1);
        Serial.print("cm  y=");
        Serial.print(distance * cosf(rad), 1);
        Serial.println("cm");
      } else {
        Serial.println("  angle=invalid");
      }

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