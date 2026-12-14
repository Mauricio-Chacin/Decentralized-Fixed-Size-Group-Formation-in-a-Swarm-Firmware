#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <string.h>
#include "DW3000.h"

/*
   UWB positioning + K-GROUP FORMATION following the paper (Salik & Selmic)  -  AGENT sketch
   (anchors keep running uwb_xy_anchor.ino, no change needed there)

   Flash this sketch on every agent. Only change AGENT_NUMBER (1, 2 or 3).

   Timing, one cycle = CYCLE_MS = 5 s, started by anchor 1's sync beacon:
     t = 0.3 / 1.3 / 2.3 s   agent 1 / 2 / 3 slot: ranges A1, A2, A3, solves (x, y), then
                             broadcasts its state: position, FREE / CLAIM / LOCKED, claim,
                             random proposal, group UUID
     t = DECIDE              every agent makes its OWN decision from what it sensed

   What each agent senses: the broadcasts of agents whose position is inside its Rsense.
   (UWB positioning plays the role of the paper's local sensing.)

   Group formation, as in the paper:
     1. FREE agent: count the FREE neighbours inside Rsense (locked agents do not count).
        If the count is EXACTLY K-1, it claims a group with them and draws a random
        128-bit proposal (UUID v4).
     2. Next cycle every member broadcasts its claim and proposal (the one-time exchange of
        random values at lock time). If all members claim exactly the same group, each member
        computes SHA-256(agent ID + proposal) for every member. The smallest hash wins and the
        winner's proposal becomes the group UUID. No leader, every member gets the same result.
        If the claims do not match, the agent goes back to FREE.
     3. LOCK: the cycle after locking, each member checks that all members report LOCKED with
        the same group UUID (protects against a lost message). Then the lock is confirmed.
     4. A confirmed lock is permanent (paper). Set LOCK_PERMANENT 0 to dissolve the group
        when a member leaves Rsense instead.

   Group indication: onboard LED blinks with a period picked from the group UUID; groups heard
   at the same time get different periods. Timed from the sync beacon, so members flash together.

   OLED: 128x64 SSD1306 on I2C1 (SDA PB7, SCL PB6).   Serial: 115200 baud.
     Position lines: agent,meas,t_ms,x,y,rms,n,r1,r2,r3
     Group lines start with '#'.
*/

// ======== Change this on every agent ========
#define AGENT_NUMBER 5          // 1 .. NUM_AGENTS

// ======== Agents and their IDs (address list, same on every agent) ========
#define NUM_AGENTS 5               // max 4 with 1 s slots in a 5 s cycle (max 8 for the claim mask)
const char *AGENT_UUID[NUM_AGENTS] = {
  "CC2B6621-F814-491F-8E88-830B8BE41670",   // agent 1
  "C843F95C-EE61-4099-B576-AE7C9CA80F75",   // agent 2
  "6B0AEAA4-FE4F-4C85-9E74-97A4BFE1734A",    // agent 3
  "C88ECC39-FACF-4748-9630-616C9F106DD0", // agent 4
  "D59D9788-43E3-485B-B93B-0041C8CE16F5"
};

// ======== Group formation ========
#define K_AGENTS 2                 // group size
#define RSENSE_CM 30.0f           // sensing radius
#define LOCK_PERMANENT 1           // 1 = paper (lock forever), 0 = dissolve when a member leaves Rsense

// ======== Onboard LED ========
// LED_RUN on the BU04-Kit pinout. Change the pin if your LED is elsewhere, and swap
// LED_ON / LED_OFF if it lights when it should be dark.
#define GROUP_LED_PIN PA1
#define LED_ON HIGH
#define LED_OFF LOW
const uint16_t BLINK_PERIODS[] = {250, 400, 600, 900, 1300, 1800};
#define NUM_PERIODS (sizeof(BLINK_PERIODS) / sizeof(BLINK_PERIODS[0]))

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
#define CYCLE_MS 5000
#define MODE_DS 1
#define MODE_BEACON 2
#define MODE_AGENT 3               // agent state broadcast (anchors ignore it)

#define SLOT_START_MS 300
#define SLOT_LEN_MS 800
#define SAMPLES_PER_ANCHOR 3
#define STEP_TIMEOUT_MS 15
#define EXCHANGE_GAP_MS 5
#define SYNC_LOST_MS 12000
#define DECIDE_MS (SLOT_START_MS + NUM_AGENTS * SLOT_LEN_MS + 100)   // after the last slot

#define AGENT_ID_BASE 10
#define MY_ID (AGENT_ID_BASE + AGENT_NUMBER)
#define MY_INDEX (AGENT_NUMBER - 1)
#define MY_SLOT_START (SLOT_START_MS + (AGENT_NUMBER - 1) * SLOT_LEN_MS)
#define MY_SLOT_END (MY_SLOT_START + SLOT_LEN_MS - 50)

// ======== OLED ========
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
bool oled_ok = false;

// ======== Positioning state ========
enum State { WAIT_BEACON, WAIT_SLOT };
State state = WAIT_BEACON;
bool synced = false;
volatile unsigned long beacon_ms = 0;
bool decided = true;

bool has_fix = false;
float pos_x = 0, pos_y = 0, pos_rms = 0;
int pos_n = 0;
bool last_failed = false;
unsigned long meas_count = 0;
float last_r[NUM_ANCHORS];
bool last_ok[NUM_ANCHORS];

// ======== Group state ========
enum GroupState : uint8_t { G_FREE = 0, G_CLAIM = 1, G_LOCKED = 2 };
const char *GSTATE_NAME[] = {"FREE", "CLAIM", "LOCKED"};

GroupState gstate = G_FREE;
uint8_t my_mask = 0;               // claimed / locked members, bit i = agent i+1 (me included)
uint8_t my_proposal[16];           // random proposal (UUID v4) for the current claim
uint8_t my_group[16];              // group UUID when locked
bool lock_confirmed = false;
uint8_t claim_cycles = 0;
int free_nb = 0, all_nb = 0;
volatile uint16_t led_period = 0;

// What I heard from the other agents (index = agent number - 1)
struct AgentInfo {
  bool heard;
  unsigned long heard_ms;
  bool pos_ok;
  float x, y;
  uint8_t gstate;
  uint8_t mask;
  uint8_t proposal[16];
  uint8_t group[16];
};
AgentInfo others[NUM_AGENTS];

HardwareTimer *led_timer = nullptr;
unsigned long last_draw = 0;

// ---------------------------------------------------------------- SHA-256 (FIPS 180-4)

static const uint32_t SHA_K[64] = {
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
};

static uint32_t shaRotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

static void shaBlock(uint32_t h[8], const uint8_t *p) {
  uint32_t w[64];
  for (int i = 0; i < 16; i++)
    w[i] = ((uint32_t)p[4 * i] << 24) | ((uint32_t)p[4 * i + 1] << 16) | ((uint32_t)p[4 * i + 2] << 8) | p[4 * i + 3];
  for (int i = 16; i < 64; i++) {
    uint32_t s0 = shaRotr(w[i - 15], 7) ^ shaRotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
    uint32_t s1 = shaRotr(w[i - 2], 17) ^ shaRotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
    w[i] = w[i - 16] + s0 + w[i - 7] + s1;
  }
  uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], k = h[7];
  for (int i = 0; i < 64; i++) {
    uint32_t t1 = k + (shaRotr(e, 6) ^ shaRotr(e, 11) ^ shaRotr(e, 25)) + ((e & f) ^ (~e & g)) + SHA_K[i] + w[i];
    uint32_t t2 = (shaRotr(a, 2) ^ shaRotr(a, 13) ^ shaRotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
    k = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
  }
  h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += k;
}

void sha256(const uint8_t *msg, size_t len, uint8_t out[32]) {
  uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  size_t i = 0;
  for (; i + 64 <= len; i += 64) shaBlock(h, msg + i);
  uint8_t blk[128];
  size_t rest = len - i;
  memset(blk, 0, sizeof(blk));
  memcpy(blk, msg + i, rest);
  blk[rest] = 0x80;
  size_t tail = (rest + 9 <= 64) ? 64 : 128;
  uint64_t bits = (uint64_t)len * 8;
  for (int b = 0; b < 8; b++) blk[tail - 1 - b] = (uint8_t)(bits >> (8 * b));
  shaBlock(h, blk);
  if (tail == 128) shaBlock(h, blk + 64);
  for (int j = 0; j < 8; j++) {
    out[4 * j] = h[j] >> 24; out[4 * j + 1] = h[j] >> 16; out[4 * j + 2] = h[j] >> 8; out[4 * j + 3] = h[j];
  }
}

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

// ---------------------------------------------------------------- Random proposals

// The STM32F103 has no hardware random generator. xoshiro128** seeded from the chip's
// unique ID and timing, and re-mixed with the DW3000 receive timestamp of every beacon
// (its low bits depend on crystal drift and radio timing, so they are unpredictable).
static uint32_t rng_s[4] = {0x9E3779B9, 0x243F6A88, 0xB7E15162, 0x6A09E667};

static uint32_t rngRotl(uint32_t x, int k) { return (x << k) | (x >> (32 - k)); }

uint32_t rngNext() {
  uint32_t r = rngRotl(rng_s[1] * 5, 7) * 9;
  uint32_t t = rng_s[1] << 9;
  rng_s[2] ^= rng_s[0]; rng_s[3] ^= rng_s[1]; rng_s[1] ^= rng_s[2]; rng_s[0] ^= rng_s[3];
  rng_s[2] ^= t; rng_s[3] = rngRotl(rng_s[3], 11);
  return r;
}

void rngMix(uint32_t v) {
  rng_s[0] ^= v;
  rng_s[1] += v * 0x9E3779B9UL;
  rngNext();
}

void rngSeed() {
  rngMix(HAL_GetUIDw0());
  rngMix(HAL_GetUIDw1());
  rngMix(HAL_GetUIDw2());
  rngMix(micros());
  for (int i = 0; i < 8; i++) rngNext();
}

void newProposal(uint8_t out[16]) {
  for (int i = 0; i < 4; i++) {
    uint32_t r = rngNext();
    out[4 * i] = r; out[4 * i + 1] = r >> 8; out[4 * i + 2] = r >> 16; out[4 * i + 3] = r >> 24;
  }
  out[6] = (out[6] & 0x0F) | 0x40;   // UUID version 4
  out[8] = (out[8] & 0x3F) | 0x80;   // RFC 4122 variant
}

// ---------------------------------------------------------------- Group helpers

float distBetween(float ax, float ay, float bx, float by) {
  return sqrtf((ax - bx) * (ax - bx) + (ay - by) * (ay - by));
}

int countBits8(uint8_t m) {
  int c = 0;
  while (m) { c += m & 1; m >>= 1; }
  return c;
}

void printUuidSerial(const uint8_t u[16]) {
  for (int i = 0; i < 16; i++) {
    if (i == 4 || i == 6 || i == 8 || i == 10) Serial.print("-");
    Serial.print("0123456789ABCDEF"[u[i] >> 4]);
    Serial.print("0123456789ABCDEF"[u[i] & 0xF]);
  }
}

void printMaskSerial(uint8_t m) {
  bool first = true;
  for (int i = 0; i < NUM_AGENTS; i++) if (m & (1 << i)) {
    if (!first) Serial.print("+");
    Serial.print("A");
    Serial.print(i + 1);
    first = false;
  }
}

// Paper's hash rule: SHA-256 of (agent ID text + proposal bytes)
void memberHash(int agent, const uint8_t proposal[16], uint8_t out[32]) {
  uint8_t msg[64];
  size_t n = strlen(AGENT_UUID[agent]);
  memcpy(msg, AGENT_UUID[agent], n);
  memcpy(msg + n, proposal, 16);
  sha256(msg, n + 16, out);
}

uint32_t uuidKey(const uint8_t u[16]) {
  return ((uint32_t)u[0] << 24) | ((uint32_t)u[1] << 16) | ((uint32_t)u[2] << 8) | u[3];
}

// Fresh = heard during the current cycle
bool fresh(int i) {
  return others[i].heard && (long)(others[i].heard_ms - beacon_ms) >= 0;
}

// ---------------------------------------------------------------- OLED

void drawScreen() {
  if (!oled_ok) return;
  unsigned long now = millis();

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.print("Agent ");
  display.print(AGENT_NUMBER);
  display.print(" ID ");
  for (int i = 0; i < 8; i++) display.print(AGENT_UUID[MY_INDEX][i]);

  display.setCursor(0, 10);
  if (has_fix) {
    display.print("x");
    display.print(pos_x, 1);
    display.setCursor(56, 10);
    display.print("y");
    display.print(pos_y, 1);
    display.setCursor(110, 10);
    display.print("cm");
  } else {
    display.print(synced ? "Measuring soon..." : "Waiting for sync");
  }

  display.setCursor(0, 20);
  display.print("Rs");
  display.print((int)RSENSE_CM);
  display.print(" K");
  display.print(K_AGENTS);
  display.print(" free nb ");
  display.print(free_nb);
  display.print("/");
  display.print(all_nb);

  if (gstate == G_LOCKED) {
    display.fillRect(0, 30, 128, 20, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setCursor(2, 31);
    display.print("LOCKED G ");
    for (int i = 0; i < 4; i++) {
      display.print("0123456789ABCDEF"[my_group[i] >> 4]);
      display.print("0123456789ABCDEF"[my_group[i] & 0xF]);
    }
    display.setCursor(2, 41);
    for (int i = 0, first = 1; i < NUM_AGENTS; i++) if (my_mask & (1 << i)) {
      if (!first) display.print("+");
      display.print("A");
      display.print(i + 1);
      first = 0;
    }
    display.print(" ");
    display.print(led_period);
    display.print("ms ");
    display.print(lock_confirmed ? (LOCK_PERMANENT ? "PERM" : "OK") : "chk");
    display.setTextColor(SSD1306_WHITE);
  } else if (gstate == G_CLAIM) {
    display.setCursor(0, 31);
    display.print("CLAIM ");
    for (int i = 0, first = 1; i < NUM_AGENTS; i++) if (my_mask & (1 << i)) {
      if (!first) display.print("+");
      display.print("A");
      display.print(i + 1);
      first = 0;
    }
    display.setCursor(0, 41);
    display.print("exchanging proposals");
  } else {
    display.setCursor(0, 31);
    display.print("FREE - no group");
    display.setCursor(0, 41);
    display.print("need exactly ");
    display.print(K_AGENTS - 1);
    display.print(" free nb");
  }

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

// ---------------------------------------------------------------- Onboard LED

void ledTick() {
  uint16_t period = led_period;
  if (period == 0) {
    digitalWrite(GROUP_LED_PIN, LED_OFF);
    return;
  }
  unsigned long phase = (millis() - beacon_ms) % period;
  digitalWrite(GROUP_LED_PIN, (phase < period / 2) ? LED_ON : LED_OFF);
}

void setupLed() {
  pinMode(GROUP_LED_PIN, OUTPUT);
  digitalWrite(GROUP_LED_PIN, LED_OFF);
  led_timer = new HardwareTimer(TIM2);
  led_timer->setOverflow(100, HERTZ_FORMAT);
  led_timer->attachInterrupt(ledTick);
  led_timer->resume();
}

// Blink period from the group UUID. All group UUIDs heard this cycle are sorted and given
// different periods, so groups that exist at the same time never blink at the same rate.
void updateLedPeriod() {
  // Blink only once every member has confirmed the lock (no flashing on a half-made lock)
  if (gstate != G_LOCKED || !lock_confirmed) { led_period = 0; return; }

  uint8_t ids[NUM_AGENTS + 1][16];
  int n = 0;
  memcpy(ids[n++], my_group, 16);
  for (int i = 0; i < NUM_AGENTS; i++) {
    if (i == MY_INDEX || !fresh(i) || others[i].gstate != G_LOCKED) continue;
    if (memcmp(others[i].group, my_group, 16) == 0) continue;
    bool dup = false;
    for (int j = 0; j < n; j++) if (memcmp(ids[j], others[i].group, 16) == 0) dup = true;
    if (!dup) memcpy(ids[n++], others[i].group, 16);
  }
  // sort by UUID so every member processes the groups in the same order
  for (int a = 1; a < n; a++)
    for (int b = a; b > 0 && memcmp(ids[b - 1], ids[b], 16) > 0; b--) {
      uint8_t t[16];
      memcpy(t, ids[b], 16); memcpy(ids[b], ids[b - 1], 16); memcpy(ids[b - 1], t, 16);
    }
  bool used[NUM_PERIODS];
  for (unsigned i = 0; i < NUM_PERIODS; i++) used[i] = false;
  for (int g = 0; g < n; g++) {
    unsigned idx = uuidKey(ids[g]) % NUM_PERIODS;
    for (unsigned t = 0; t < NUM_PERIODS && used[idx]; t++) idx = (idx + 1) % NUM_PERIODS;
    used[idx] = true;
    if (memcmp(ids[g], my_group, 16) == 0) led_period = BLINK_PERIODS[idx];
  }
}

// ---------------------------------------------------------------- Agent broadcast

// 44-byte frame:
//  0 mode | 1 my radio ID | 2 0xFF | 3 flags: bits0-1 group state, bit2 position valid
//  4-5 x (0.1 cm) | 6-7 y (0.1 cm) | 8 member mask | 9-11 reserved
//  12-27 proposal (CLAIM) | 28-43 group UUID (LOCKED)
#define AGENT_FRAME_LEN 44

int16_t toTenthCm(float v) {
  float t = v * 10.0f;
  if (t > 32767.0f) t = 32767.0f;
  if (t < -32768.0f) t = -32768.0f;
  return (int16_t)lroundf(t);
}

void broadcastState() {
  uint8_t f[AGENT_FRAME_LEN];
  memset(f, 0, sizeof(f));
  f[0] = MODE_AGENT;
  f[1] = MY_ID;
  f[2] = 0xFF;
  f[3] = (uint8_t)gstate | (has_fix ? 0x04 : 0);
  int16_t xi = toTenthCm(pos_x), yi = toTenthCm(pos_y);
  f[4] = xi; f[5] = xi >> 8; f[6] = yi; f[7] = yi >> 8;
  f[8] = my_mask;
  memcpy(f + 12, my_proposal, 16);
  memcpy(f + 28, my_group, 16);

  DW3000.forceTRXOff();
  DW3000.clearSystemStatus();
  for (int w = 0; w < AGENT_FRAME_LEN / 4; w++) {   // little-endian words, like the library
    uint32_t word = (uint32_t)f[4 * w] | ((uint32_t)f[4 * w + 1] << 8) |
                    ((uint32_t)f[4 * w + 2] << 16) | ((uint32_t)f[4 * w + 3] << 24);
    DW3000.write(0x14, 4 * w, word, 4);
  }
  DW3000.setFrameLength(AGENT_FRAME_LEN);
  DW3000.standardTX();
  unsigned long t0 = millis();
  while (!DW3000.sentFrameSucc() && millis() - t0 < 5);
  DW3000.clearSystemStatus();
}

void readAgentFrame(int i) {
  uint8_t f[AGENT_FRAME_LEN];
  for (int w = 0; w < AGENT_FRAME_LEN / 4; w++) {
    uint32_t word = DW3000.read(0x12, 4 * w);
    f[4 * w] = word; f[4 * w + 1] = word >> 8; f[4 * w + 2] = word >> 16; f[4 * w + 3] = word >> 24;
  }
  AgentInfo &a = others[i];
  a.gstate = f[3] & 0x03;
  a.pos_ok = (f[3] & 0x04) != 0;
  a.x = (int16_t)(f[4] | (f[5] << 8)) / 10.0f;
  a.y = (int16_t)(f[6] | (f[7] << 8)) / 10.0f;
  a.mask = f[8];
  memcpy(a.proposal, f + 12, 16);
  memcpy(a.group, f + 28, 16);
  a.heard_ms = millis();
  a.heard = true;
}

void handleIncoming() {
  int st = DW3000.receivedFrameSucc();
  if (st == 0) return;
  if (st == 2) {
    DW3000.clearSystemStatus();
    DW3000.standardRX();
    return;
  }

  uint8_t mode, snd, dst, stg;
  readHeader(mode, snd, dst, stg);

  if (mode == MODE_BEACON && snd == BEACON_ANCHOR_ID && state == WAIT_BEACON) {
    rngMix((uint32_t)DW3000.readRXTimestamp());   // fresh randomness every cycle
    beacon_ms = millis();
    synced = true;
    decided = false;
    state = WAIT_SLOT;
  } else if (mode == MODE_AGENT && snd != MY_ID &&
             snd > AGENT_ID_BASE && snd <= AGENT_ID_BASE + NUM_AGENTS) {
    readAgentFrame(snd - AGENT_ID_BASE - 1);
  }
  DW3000.clearSystemStatus();
  DW3000.standardRX();
}

// ---------------------------------------------------------------- Group decision (local)

// Is agent i sensed by me this cycle: fresh broadcast with a position inside my Rsense
bool sensed(int i) {
  if (i == MY_INDEX || !has_fix || !fresh(i) || !others[i].pos_ok) return false;
  return distBetween(pos_x, pos_y, others[i].x, others[i].y) <= RSENSE_CM;
}

void becomeFree(const char *why) {
  if (gstate != G_FREE) {
    Serial.print("# -> FREE (");
    Serial.print(why);
    Serial.println(")");
  }
  gstate = G_FREE;
  my_mask = 0;
  lock_confirmed = false;
  claim_cycles = 0;
  memset(my_group, 0, 16);
}

void decideGroup() {
  // Neighbour counts (what I sense this cycle)
  free_nb = 0;
  all_nb = 0;
  uint8_t free_mask = 0;
  for (int i = 0; i < NUM_AGENTS; i++) {
    if (!sensed(i)) continue;
    all_nb++;
    if (others[i].gstate != G_LOCKED) { free_nb++; free_mask |= (1 << i); }
  }

  if (gstate == G_LOCKED) {
    if (!lock_confirmed) {
      // Every member must report LOCKED with the same group UUID
      bool agreed = true;
      for (int i = 0; i < NUM_AGENTS; i++) {
        if (i == MY_INDEX || !(my_mask & (1 << i))) continue;
        if (!fresh(i) || others[i].gstate != G_LOCKED || memcmp(others[i].group, my_group, 16) != 0) agreed = false;
      }
      if (agreed) {
        lock_confirmed = true;
        Serial.println("# lock CONFIRMED by all members");
      } else {
        becomeFree("lock not confirmed by every member");
      }
    } else if (!LOCK_PERMANENT) {
      // Optional: dissolve when a member is no longer inside Rsense
      bool together = true;
      for (int i = 0; i < NUM_AGENTS; i++) {
        if (i == MY_INDEX || !(my_mask & (1 << i))) continue;
        if (!sensed(i)) together = false;
      }
      if (!together) becomeFree("member left Rsense, group dissolved");
    }
  } else if (gstate == G_CLAIM && (free_mask | (1 << MY_INDEX)) != my_mask) {
    // What I sense changed since I claimed: the claim is no longer valid
    becomeFree("free neighbours changed");
  } else if (gstate == G_CLAIM) {
    // Lock only if every member claims exactly the same group
    bool match = true;
    for (int i = 0; i < NUM_AGENTS; i++) {
      if (i == MY_INDEX || !(my_mask & (1 << i))) continue;
      if (!sensed(i) || others[i].gstate != G_CLAIM || others[i].mask != my_mask) match = false;
    }
    if (match) {
      // Hash rule: smallest SHA-256(ID + proposal) wins, its proposal is the group UUID
      int winner = MY_INDEX;
      uint8_t best[32], h[32];
      memberHash(MY_INDEX, my_proposal, best);
      for (int i = 0; i < NUM_AGENTS; i++) {
        if (i == MY_INDEX || !(my_mask & (1 << i))) continue;
        memberHash(i, others[i].proposal, h);
        if (memcmp(h, best, 32) < 0) { memcpy(best, h, 32); winner = i; }
      }
      memcpy(my_group, winner == MY_INDEX ? my_proposal : others[winner].proposal, 16);
      gstate = G_LOCKED;
      lock_confirmed = false;
      Serial.print("# LOCKED ");
      printMaskSerial(my_mask);
      Serial.print(" group ");
      printUuidSerial(my_group);
      Serial.print(" (smallest hash: A");
      Serial.print(winner + 1);
      Serial.println(")");
    } else if (++claim_cycles >= 2) {
      becomeFree("claims did not match");
    }
  }

  // FREE agents (also the ones that just went back to FREE): exact K-1 trigger
  if (gstate == G_FREE && has_fix && free_nb == K_AGENTS - 1) {
    gstate = G_CLAIM;
    my_mask = free_mask | (1 << MY_INDEX);
    claim_cycles = 0;
    newProposal(my_proposal);
    Serial.print("# CLAIM ");
    printMaskSerial(my_mask);
    Serial.print(" proposal ");
    printUuidSerial(my_proposal);
    Serial.println();
  }

  updateLedPeriod();

  // # group,agent,meas,state,members,group_uuid,period_ms,free_nb,all_nb
  Serial.print("# group,");
  Serial.print(AGENT_NUMBER); Serial.print(",");
  Serial.print(meas_count);   Serial.print(",");
  Serial.print(GSTATE_NAME[gstate]); Serial.print(",");
  if (my_mask) printMaskSerial(my_mask); else Serial.print("-");
  Serial.print(",");
  if (gstate == G_LOCKED) printUuidSerial(my_group); else Serial.print("-");
  Serial.print(",");
  Serial.print(led_period); Serial.print(",");
  Serial.print(free_nb); Serial.print(",");
  Serial.println(all_nb);
}

// ---------------------------------------------------------------- Measurement

void printNum(float v, bool ok) {
  if (ok) Serial.print(v, 1); else Serial.print("nan");
}

void doMeasurement() {
  unsigned long slot_end_abs = beacon_ms + MY_SLOT_END;

  for (int i = 0; i < NUM_ANCHORS; i++) {
    last_ok[i] = measureAnchor(ANCHOR_ID[i], last_r[i], slot_end_abs);
  }

  float x = 0, y = 0, rms = 0;
  int n = solvePosition(last_r, last_ok, x, y, rms);
  meas_count++;

  if (n > 0) {
    pos_x = x; pos_y = y; pos_rms = rms; pos_n = n;
    has_fix = true;
    last_failed = false;
  } else {
    last_failed = true;
  }

  broadcastState();                // still inside our slot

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

  for (int i = 0; i < NUM_AGENTS; i++) others[i].heard = false;
  memset(my_proposal, 0, 16);
  memset(my_group, 0, 16);
  setupLed();

  oled_ok = setupOled();
  if (!oled_ok) Serial.println("[WARNING] OLED not found, continuing without it.");
  drawScreen();

  setupChip();
  rngSeed();

  Serial.print("> K-GROUP AGENT ");
  Serial.print(AGENT_NUMBER);
  Serial.print(" ");
  Serial.print(AGENT_UUID[MY_INDEX]);
  Serial.print(" (radio ID ");
  Serial.print(MY_ID);
  Serial.print("), K=");
  Serial.print(K_AGENTS);
  Serial.print(", Rsense=");
  Serial.print(RSENSE_CM, 0);
  Serial.println(LOCK_PERMANENT ? " cm, permanent lock <" : " cm, dissolve on leaving Rsense <");
  Serial.println("agent,meas,t_ms,x,y,rms,n,r1,r2,r3");

  DW3000.standardRX();
}

void loop() {
  handleIncoming();

  unsigned long since = millis() - beacon_ms;

  if (state == WAIT_SLOT && since >= MY_SLOT_START) {
    doMeasurement();
    state = WAIT_BEACON;
    DW3000.clearSystemStatus();
    DW3000.standardRX();
    drawScreen();
    last_draw = millis();
  }

  if (synced && !decided && since >= DECIDE_MS) {
    decideGroup();
    decided = true;
    drawScreen();
    last_draw = millis();
  }

  if (millis() - last_draw >= 1000) {
    bool near_slot = (state == WAIT_SLOT) && (millis() - beacon_ms + 60 >= MY_SLOT_START);
    if (!near_slot) {
      drawScreen();
      last_draw = millis();
    }
  }
}
