#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include "DW3000.h"

/*
   UWB (x, y) test with 3 anchors and 2 agents  -  AGENT sketch

   Flash this sketch on both agents. Only change AGENT_NUMBER (1 or 2).

   How the timing works (one cycle = CYCLE_MS = 5 s):
     t = 0         anchor 1 sends a sync beacon
     t = 0.3 s     agent 1 slot: ranges with A1, then A2, then A3, solves (x, y)
     t = 1.3 s     agent 2 slot: same thing
     t = 2.3..5 s  quiet
   Each agent keeps (holds) its position on the OLED until its next slot, 5 s later.

   Per anchor the agent does SAMPLES_PER_ANCHOR double-sided exchanges and keeps the
   median. With 3 anchors the position is a least-squares fit; if one anchor fails,
   it falls back to 2 anchors and picks the solution closer to the grid centre.

   OLED: 128x64 SSD1306 on I2C1 (SDA PB7, SCL PB6), same as bu04_oled_test.
   Serial: 115200 baud, one CSV line per position:
     agent,meas,t_ms,x,y,rms,n,r1,r2,r3
*/

// ======== Change this on every agent ========
#define AGENT_NUMBER 2             // 1 or 2

// ======== Grid and anchors (cm) ========
#define NUM_ANCHORS 3
const uint8_t ANCHOR_ID[NUM_ANCHORS] = {1, 2, 3};
const float ANCHOR_X[NUM_ANCHORS] = {0.0f, 200.0f, 200.0f};
const float ANCHOR_Y[NUM_ANCHORS] = {0.0f, 0.0f, 200.0f};
#define GRID_W_CM 200.0f
#define GRID_H_CM 200.0f

// Range correction from the Dec 10 test (every range read ~17.5 cm long).
// Set to 0 if your antenna delay is already calibrated for these boards.
#define DIST_OFFSET_CM 0.0f

// ======== Timing (must match the anchor sketch) ========
#define BEACON_ANCHOR_ID 1
#define CYCLE_MS 5000              // hold time between measurements
#define MODE_DS 1
#define MODE_BEACON 2

#define SLOT_START_MS 300          // first slot starts this long after the beacon
#define SLOT_LEN_MS 1000           // each agent's slot length
#define SAMPLES_PER_ANCHOR 3       // exchanges per anchor (median is kept)
#define STEP_TIMEOUT_MS 15         // wait for each anchor reply
#define EXCHANGE_GAP_MS 5          // pause between exchanges
#define SYNC_LOST_MS 12000         // no beacon for this long = "waiting for sync"

#define MY_ID (10 + AGENT_NUMBER)  // agent 1 = ID 11, agent 2 = ID 12
#define MY_SLOT_START (SLOT_START_MS + (AGENT_NUMBER - 1) * SLOT_LEN_MS)
#define MY_SLOT_END (MY_SLOT_START + SLOT_LEN_MS - 50)   // 50 ms safety margin

// ======== OLED ========
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
bool oled_ok = false;

// ======== State ========
enum State { WAIT_BEACON, WAIT_SLOT };
State state = WAIT_BEACON;
bool synced = false;
unsigned long beacon_ms = 0;       // millis() when the last beacon was received

bool has_fix = false;
float pos_x = 0, pos_y = 0, pos_rms = 0;
int pos_n = 0;
bool last_failed = false;
unsigned long meas_count = 0;
float last_r[NUM_ANCHORS];
bool last_ok[NUM_ANCHORS];

unsigned long last_draw = 0;

// ---------------------------------------------------------------- DW3000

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
  DW3000.setVerbose(false);
  DW3000.setSenderID(MY_ID);
  DW3000.clearSystemStatus();
}

// Frame header in the RX buffer: byte0 = mode, byte1 = sender, byte2 = destination, byte3 = stage
void readHeader(uint8_t &mode, uint8_t &snd, uint8_t &dst, uint8_t &stg) {
  uint32_t h = DW3000.read(0x12, 0x00);
  mode = h & 0x7;
  snd = (h >> 8) & 0xFF;
  dst = (h >> 16) & 0xFF;
  stg = (h >> 24) & 0x7;
}

// Waits for a ranging frame from 'sender' to us with the given stage.
// Other frames (other agent, other anchors) are ignored. Returns true if it arrived in time.
bool waitForFrame(uint8_t sender, uint8_t stage, uint32_t timeout_ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < timeout_ms) {
    int st = DW3000.receivedFrameSucc();
    if (st == 0) continue;
    if (st == 2) {
      DW3000.clearSystemStatus();
      DW3000.standardRX();
      continue;
    }
    uint8_t mode, snd, dst, stg;
    readHeader(mode, snd, dst, stg);
    DW3000.clearSystemStatus();
    if (mode == MODE_DS && snd == sender && dst == MY_ID && stg == stage) return true;
    DW3000.standardRX();
  }
  DW3000.forceTRXOff();
  DW3000.clearSystemStatus();
  return false;
}

// One double-sided exchange with one anchor. Returns true and the distance in cm.
bool rangeOnce(uint8_t anchor_id, float &cm) {
  DW3000.forceTRXOff();
  DW3000.clearSystemStatus();
  DW3000.setDestinationID(anchor_id);

  DW3000.ds_sendFrame(1);
  unsigned long long tx = DW3000.readTXTimestamp();

  if (!waitForFrame(anchor_id, 2, STEP_TIMEOUT_MS)) return false;

  unsigned long long rx = DW3000.readRXTimestamp();
  DW3000.ds_sendFrame(3);
  uint32_t t_roundA = (uint32_t)DW3000.tsDiff(rx, tx);
  tx = DW3000.readTXTimestamp();
  uint32_t t_replyA = (uint32_t)DW3000.tsDiff(tx, rx);

  if (!waitForFrame(anchor_id, 4, STEP_TIMEOUT_MS)) return false;

  int clock_offset = DW3000.getRawClockOffset();
  uint32_t t_roundB = DW3000.read(0x12, 0x04);
  uint32_t t_replyB = DW3000.read(0x12, 0x08);
  int ranging_time = DW3000.ds_processRTInfo(t_roundA, t_replyA, t_roundB, t_replyB, clock_offset);

  float d = (float)DW3000.convertToCM(ranging_time) - DIST_OFFSET_CM;
  if (d < -50.0f || d > 2000.0f) return false;   // clearly broken reading
  if (d < 0.0f) d = 0.0f;
  cm = d;
  return true;
}

void sortFloats(float *v, int n) {
  for (int i = 1; i < n; i++) {
    float k = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
    v[j + 1] = k;
  }
}

// SAMPLES_PER_ANCHOR good exchanges (a few retries allowed), returns the median.
bool measureAnchor(uint8_t anchor_id, float &cm, unsigned long slot_end_abs) {
  float s[SAMPLES_PER_ANCHOR];
  int got = 0;
  for (int attempt = 0; attempt < SAMPLES_PER_ANCHOR * 2 && got < SAMPLES_PER_ANCHOR; attempt++) {
    if ((long)(millis() - slot_end_abs) >= 0) break;   // never run past our slot
    float d;
    if (rangeOnce(anchor_id, d)) s[got++] = d;
    delay(EXCHANGE_GAP_MS);
  }
  if (got == 0) return false;
  sortFloats(s, got);
  cm = (got % 2) ? s[got / 2] : 0.5f * (s[got / 2 - 1] + s[got / 2]);
  return true;
}

// ---------------------------------------------------------------- Position

// How far (cm) a point is outside the grid; 0 if inside.
float outsideGrid(float x, float y) {
  float ox = (x < 0) ? -x : (x > GRID_W_CM ? x - GRID_W_CM : 0);
  float oy = (y < 0) ? -y : (y > GRID_H_CM ? y - GRID_H_CM : 0);
  return ox + oy;
}

// Returns the number of anchors used (0 = no solution).
int solvePosition(const float r[], const bool ok[], float &x, float &y, float &rms) {
  int idx[NUM_ANCHORS];
  int n = 0;
  for (int i = 0; i < NUM_ANCHORS; i++) if (ok[i]) idx[n++] = i;
  if (n < 2) return 0;

  if (n == 2) {
    // Two circles cross at two mirror-image points. Keep the one inside the grid.
    // If both are inside (e.g. A1 + A3, which sit on the grid diagonal) there is no
    // way to tell them apart, so report no solution instead of guessing.
    int a = idx[0], b = idx[1];
    float dx = ANCHOR_X[b] - ANCHOR_X[a], dy = ANCHOR_Y[b] - ANCHOR_Y[a];
    float D = sqrtf(dx * dx + dy * dy);
    if (D < 1.0f) return 0;
    float along = (r[a] * r[a] - r[b] * r[b] + D * D) / (2.0f * D);
    float h2 = r[a] * r[a] - along * along;
    float h = (h2 > 0.0f) ? sqrtf(h2) : 0.0f;          // circles not touching: closest point
    float px = ANCHOR_X[a] + along * dx / D, py = ANCHOR_Y[a] + along * dy / D;
    float x1 = px - h * dy / D, y1 = py + h * dx / D;
    float x2 = px + h * dy / D, y2 = py - h * dx / D;
    float out1 = outsideGrid(x1, y1), out2 = outsideGrid(x2, y2);
    if (h > 2.0f && out1 == 0.0f && out2 == 0.0f) return 0;   // ambiguous
    if (out1 <= out2) { x = x1; y = y1; } else { x = x2; y = y2; }
  } else {
    // Linear first guess: subtract the first anchor's circle from the others
    int k = idx[0];
    float a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
    for (int j = 1; j < n; j++) {
      int i = idx[j];
      float ax = 2.0f * (ANCHOR_X[i] - ANCHOR_X[k]);
      float ay = 2.0f * (ANCHOR_Y[i] - ANCHOR_Y[k]);
      float bb = r[k] * r[k] - r[i] * r[i]
                 + ANCHOR_X[i] * ANCHOR_X[i] - ANCHOR_X[k] * ANCHOR_X[k]
                 + ANCHOR_Y[i] * ANCHOR_Y[i] - ANCHOR_Y[k] * ANCHOR_Y[k];
      a11 += ax * ax; a12 += ax * ay; a22 += ay * ay;
      b1 += ax * bb;  b2 += ay * bb;
    }
    float det = a11 * a22 - a12 * a12;
    if (fabsf(det) < 1e-3f) { x = GRID_W_CM / 2; y = GRID_H_CM / 2; }
    else { x = (a22 * b1 - a12 * b2) / det; y = (a11 * b2 - a12 * b1) / det; }

    // Refine: least squares on the actual range errors (Gauss-Newton)
    for (int it = 0; it < 10; it++) {
      float h11 = 0, h12 = 0, h22 = 0, g1 = 0, g2 = 0;
      for (int j = 0; j < n; j++) {
        int i = idx[j];
        float ex = x - ANCHOR_X[i], ey = y - ANCHOR_Y[i];
        float d = sqrtf(ex * ex + ey * ey);
        if (d < 0.1f) d = 0.1f;
        float jx = ex / d, jy = ey / d, e = d - r[i];
        h11 += jx * jx; h12 += jx * jy; h22 += jy * jy;
        g1 += jx * e;   g2 += jy * e;
      }
      float dt = h11 * h22 - h12 * h12;
      if (fabsf(dt) < 1e-6f) break;
      float sx = -(h22 * g1 - h12 * g2) / dt;
      float sy = -(h11 * g2 - h12 * g1) / dt;
      x += sx; y += sy;
      if (fabsf(sx) < 0.01f && fabsf(sy) < 0.01f) break;
    }
  }

  float sum = 0;
  for (int j = 0; j < n; j++) {
    int i = idx[j];
    float d = sqrtf((x - ANCHOR_X[i]) * (x - ANCHOR_X[i]) + (y - ANCHOR_Y[i]) * (y - ANCHOR_Y[i]));
    sum += (d - r[i]) * (d - r[i]);
  }
  rms = sqrtf(sum / n);
  return n;
}

// ---------------------------------------------------------------- OLED

bool setupOled() {
  Wire.setSDA(PB7);
  Wire.setSCL(PB6);
  Wire.begin();
  Wire.setClock(400000);           // faster screen updates

  uint8_t addr = 0;
  for (uint8_t a = 0x3C; a <= 0x3D; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { addr = a; break; }
  }
  if (addr == 0) return false;
  return display.begin(SSD1306_SWITCHCAPVCC, addr);
}

void drawScreen() {
  if (!oled_ok) return;
  unsigned long now = millis();

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("Agent ");
  display.print(AGENT_NUMBER);
  if (meas_count > 0) {
    display.setCursor(84, 0);
    display.print("#");
    display.print(meas_count);
  }

  if (!has_fix) {
    display.setCursor(0, 26);
    display.print(synced ? "Measuring soon..." : "Waiting for sync");
  } else {
    display.setTextSize(2);
    display.setCursor(0, 14);
    display.print("x");
    display.setCursor(24, 14);
    display.print(pos_x, 1);
    display.setCursor(0, 34);
    display.print("y");
    display.setCursor(24, 34);
    display.print(pos_y, 1);
    display.setTextSize(1);
    display.setCursor(110, 20);
    display.print("cm");
    display.setCursor(110, 40);
    display.print("cm");
  }

  display.setTextSize(1);
  display.setCursor(0, 56);
  if (!synced || now - beacon_ms > SYNC_LOST_MS) {
    display.print("no sync beacon");
  } else {
    if (last_failed) display.print("fail,kept");
    else if (has_fix) { display.print(pos_n); display.print("/3 anc"); }
    long next_ms = (long)(beacon_ms + MY_SLOT_START) - (long)now;
    if (state == WAIT_BEACON) next_ms += CYCLE_MS;
    display.setCursor(72, 56);
    display.print("next ");
    if (next_ms < 0) display.print("--");
    else { display.print((next_ms + 999) / 1000); display.print("s"); }
  }

  display.display();
}

// ---------------------------------------------------------------- Measurement

void printNum(float v, bool ok) {
  if (ok) Serial.print(v, 1); else Serial.print("nan");
}

void doMeasurement() {
  unsigned long slot_end_abs = beacon_ms + MY_SLOT_END;

  // A1, then A2, then A3
  for (int i = 0; i < NUM_ANCHORS; i++) {
    last_ok[i] = measureAnchor(ANCHOR_ID[i], last_r[i], slot_end_abs);
  }

  float x, y, rms;
  int n = solvePosition(last_r, last_ok, x, y, rms);
  meas_count++;

  if (n > 0) {
    pos_x = x; pos_y = y; pos_rms = rms; pos_n = n;
    has_fix = true;
    last_failed = false;
  } else {
    last_failed = true;            // keep showing the previous position
  }

  // CSV: agent,meas,t_ms,x,y,rms,n,r1,r2,r3
  Serial.print(AGENT_NUMBER); Serial.print(",");
  Serial.print(meas_count);   Serial.print(",");
  Serial.print(millis());     Serial.print(",");
  printNum(x, n > 0);         Serial.print(",");
  printNum(y, n > 0);         Serial.print(",");
  printNum(rms, n > 0);       Serial.print(",");
  Serial.print(n);
  for (int i = 0; i < NUM_ANCHORS; i++) {
    Serial.print(",");
    printNum(last_r[i], last_ok[i]);
  }
  Serial.println();
}

// ---------------------------------------------------------------- Main

void setup() {
  Serial.begin(115200);
  delay(500);

  oled_ok = setupOled();
  if (!oled_ok) Serial.println("[WARNING] OLED not found, continuing without it.");
  drawScreen();

  setupChip();

  Serial.print("> UWB XY AGENT ");
  Serial.print(AGENT_NUMBER);
  Serial.print(" (ID ");
  Serial.print(MY_ID);
  Serial.print("), slot ");
  Serial.print(MY_SLOT_START);
  Serial.println(" ms after beacon <");
  Serial.println("agent,meas,t_ms,x,y,rms,n,r1,r2,r3");

  DW3000.standardRX();             // listen for the sync beacon
}

void loop() {
  unsigned long now = millis();

  if (state == WAIT_BEACON) {
    int st = DW3000.receivedFrameSucc();
    if (st == 2) {
      DW3000.clearSystemStatus();
      DW3000.standardRX();
    } else if (st == 1) {
      uint8_t mode, snd, dst, stg;
      readHeader(mode, snd, dst, stg);
      DW3000.clearSystemStatus();
      if (mode == MODE_BEACON && snd == BEACON_ANCHOR_ID) {
        beacon_ms = now;
        synced = true;
        state = WAIT_SLOT;         // radio stays idle until our slot
        drawScreen();
        last_draw = millis();
      } else {
        DW3000.standardRX();       // the other agent's ranging, ignore
      }
    }
  } else if (state == WAIT_SLOT) {
    if (now - beacon_ms >= MY_SLOT_START) {
      doMeasurement();
      state = WAIT_BEACON;
      DW3000.clearSystemStatus();
      DW3000.standardRX();
      drawScreen();
      last_draw = millis();
    }
  }

  // Refresh the countdown once per second. Never inside our slot, so the screen
  // cannot delay the ranging (the beacon is latched by the chip if it arrives meanwhile).
  if (millis() - last_draw >= 1000) {
    bool near_slot = (state == WAIT_SLOT) && (millis() - beacon_ms + 60 >= MY_SLOT_START);
    if (!near_slot) {
      drawScreen();
      last_draw = millis();
    }
  }
}
