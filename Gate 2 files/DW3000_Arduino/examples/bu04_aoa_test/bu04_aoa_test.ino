#include "DW3000.h"

/*
   BU04 Angle of Arrival test

   Flash the same sketch on two BU04 boards:
     - one with ROLE_ANCHOR 0  -> TAG: sends a frame every TAG_INTERVAL_MS
     - one with ROLE_ANCHOR 1  -> ANCHOR: receives, prints PDoA and angle

   Anchor serial commands (115200 baud):
     c  -> calibrate the 0 degree offset (place the tag straight in front first)
     i  -> invert left/right
*/

#define ROLE_ANCHOR 1             // 1 = anchor (measures angle), 0 = tag (transmits)

#define ANTENNA_SPACING_MM 23.1f  // centre-to-centre distance of the two BU04 antennas, measure it
#define PDOA_OFFSET_RAD 0.0f      // paste the value printed by calibration here
#define TAG_INTERVAL_MS 20
#define PRINT_EVERY 10            // anchor prints the average of this many readings

static bool inverted = false;

void setupChip() {
  DW3000.begin();
  DW3000.hardReset();
  delay(200);

  if (!DW3000.checkSPI()) {
    Serial.println("[ERROR] No SPI connection to DW3000.");
    while (1);
  }
  while (!DW3000.checkForIDLE()) {
    Serial.println("[ERROR] IDLE1 FAILED");
    delay(1000);
  }
  DW3000.softReset();
  delay(200);
  if (!DW3000.checkForIDLE()) {
    Serial.println("[ERROR] IDLE2 FAILED");
    while (1);
  }

  DW3000.init();
  DW3000.setupGPIO();
  DW3000.configureAsTX();

  DW3000.enablePDoA();              // must be called on BOTH boards
  DW3000.setAntennaSpacing(ANTENNA_SPACING_MM);
  DW3000.setPDoAOffset(PDOA_OFFSET_RAD);

  DW3000.clearSystemStatus();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  setupChip();
  Serial.println(ROLE_ANCHOR ? "> BU04 AoA ANCHOR <" : "> BU04 AoA TAG <");
}

#if ROLE_ANCHOR

static float sum_sin = 0, sum_cos = 0;
static int count = 0;
static unsigned long rejected = 0;

void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'c') {
    Serial.println("[INFO] Calibrating... keep the tag straight ahead.");
    float off = DW3000.calibratePDoAOffset(200, 15000);
    Serial.print("[INFO] Put this in PDOA_OFFSET_RAD: ");
    Serial.println(off, 4);
    sum_sin = sum_cos = 0;
    count = 0;
  } else if (c == 'i') {
    inverted = !inverted;
    DW3000.setAoAInverted(inverted);
    Serial.println(inverted ? "[INFO] Angle inverted" : "[INFO] Angle normal");
  }
}

void loop() {
  handleSerial();

  DW3000.standardRX();
  int rx;
  unsigned long t0 = millis();
  while (!(rx = DW3000.receivedFrameSucc())) {
    if (millis() - t0 > 200) break; // keep serial responsive
  }

  if (rx == 1) {
    float pdoa;
    if (DW3000.readPDoA(pdoa)) {     // before clearSystemStatus()!
      sum_sin += sinf(pdoa);
      sum_cos += cosf(pdoa);
      count++;
    } else {
      rejected++;
    }
  }
  DW3000.clearSystemStatus();

  if (count >= PRINT_EVERY) {
    float pdoa_avg = atan2f(sum_sin, sum_cos); // circular mean
    Serial.print("raw=");
    Serial.print(DW3000.getRawPDoA());
    Serial.print("  pdoa(deg)=");
    Serial.print(pdoa_avg * 180.0f / PI, 1);
    Serial.print("  angle(deg)=");
    Serial.print(DW3000.pdoaToAoA(pdoa_avg), 1);
    Serial.print("  rejected=");
    Serial.println(rejected);
    sum_sin = sum_cos = 0;
    count = 0;
  }
}

#else  // TAG

static int frame = 0;

void loop() {
  DW3000.setTXFrame(++frame & 0x3FF);
  DW3000.setFrameLength(9);
  DW3000.standardTX();

  unsigned long t0 = millis();
  while (!DW3000.sentFrameSucc()) {
    if (millis() - t0 > 50) {
      Serial.println("[ERROR] TX timeout");
      break;
    }
  }
  DW3000.clearSystemStatus();
  delay(TAG_INTERVAL_MS);
}

#endif
