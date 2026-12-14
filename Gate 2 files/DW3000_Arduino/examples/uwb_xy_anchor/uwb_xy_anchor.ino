#include "DW3000.h"

/*
   UWB (x, y) test with 3 anchors and 2 agents  -  ANCHOR sketch

   Flash this sketch on all 3 anchors. Only change ANCHOR_NUMBER (1, 2 or 3).

   What an anchor does:
     - Listens all the time and answers double-sided ranging requests that are
       addressed to its own ID (frames for other anchors are ignored silently).
     - Anchor 1 is also the "clock" of the system: every CYCLE_MS it sends a short
       sync beacon. Each agent measures in its own time slot after that beacon,
       so the two agents never range at the same time.

   Anchor positions are set in the AGENT sketch (default: A1 (0,0), A2 (200,0), A3 (200,200) cm).
   Point every anchor at the centre of the grid.

   Serial: 115200 baud.
*/

// ======== Change this on every anchor ========
#define ANCHOR_NUMBER 1            // 1, 2 or 3

// ======== Must match the agent sketch ========
#define BEACON_ANCHOR_ID 1         // the anchor that sends the sync beacon
#define CYCLE_MS 5000              // beacon period = how long agents keep a position
#define MODE_DS 1                  // double-sided ranging frame
#define MODE_BEACON 2              // sync beacon frame

#define MY_ID ANCHOR_NUMBER
#define STEP_TIMEOUT_MS 10         // give up on an exchange if the agent goes quiet
#define PRINT_EXCHANGES 0          // 1 = print every answered exchange (slows things a little)

static int stage = 0;              // 0 = waiting for stage-1 frame, 2 = waiting for stage-3 frame
static uint8_t agent = 0;          // agent we are currently ranging with
static unsigned long long rx = 0, tx = 0;
static uint32_t t_replyB = 0;
static unsigned long stage_t0 = 0;
static unsigned long last_beacon = 0;
static unsigned long answered = 0;
static unsigned long last_report = 0;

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
  DW3000.setVerbose(false);        // keep library messages out of the timing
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

void sendBeacon() {
  DW3000.forceTRXOff();
  DW3000.clearSystemStatus();
  DW3000.write(0x14, 0x00, MODE_BEACON, 1);
  DW3000.write(0x14, 0x01, MY_ID, 1);
  DW3000.write(0x14, 0x02, 0xFF, 1);   // broadcast
  DW3000.write(0x14, 0x03, 0, 1);
  DW3000.setFrameLength(4);
  DW3000.standardTX();
  unsigned long t0 = millis();
  while (!DW3000.sentFrameSucc() && millis() - t0 < 5);
  DW3000.clearSystemStatus();
  DW3000.standardRX();
}

// A valid stage-1 frame for us arrived: answer it (stage 2).
void startExchange(uint8_t from) {
  agent = from;
  DW3000.setDestinationID(agent);
  DW3000.ds_sendFrame(2);              // sends, then switches to RX by itself
  rx = DW3000.readRXTimestamp();
  tx = DW3000.readTXTimestamp();
  t_replyB = (uint32_t)DW3000.tsDiff(tx, rx);
  stage = 2;
  stage_t0 = millis();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  setupChip();
  Serial.print("> UWB XY ANCHOR ");
  Serial.print(ANCHOR_NUMBER);
  Serial.println(ANCHOR_NUMBER == BEACON_ANCHOR_ID ? " (sends sync beacon) <" : " <");
  DW3000.standardRX();
  last_beacon = millis();
}

void loop() {
  unsigned long now = millis();

  // Anchor 1 keeps the beat. Never interrupts an exchange in progress.
  if (MY_ID == BEACON_ANCHOR_ID && stage == 0 && now - last_beacon >= CYCLE_MS) {
    sendBeacon();
    last_beacon = now;
  }

  int st = DW3000.receivedFrameSucc();

  if (st == 2) {                      // receive error: clear and listen again
    DW3000.clearSystemStatus();
    DW3000.standardRX();
  } else if (st == 1) {
    uint8_t mode, snd, dst, stg;
    readHeader(mode, snd, dst, stg);
    DW3000.clearSystemStatus();

    bool forMe = (mode == MODE_DS && dst == MY_ID);

    if (forMe && stg == 1) {
      // New request (also restarts if the agent retried while we were waiting)
      startExchange(snd);
    } else if (forMe && stage == 2 && stg == 3 && snd == agent) {
      rx = DW3000.readRXTimestamp();
      uint32_t t_roundB = (uint32_t)DW3000.tsDiff(rx, tx);

      // ds_sendRTInfo() writes byte1 = destination and byte2 = sender (swapped compared
      // with ds_sendFrame). Swap the IDs here so the frame reads byte1 = anchor, byte2 = agent.
      DW3000.setSenderID(agent);
      DW3000.setDestinationID(MY_ID);
      DW3000.ds_sendRTInfo(t_roundB, t_replyB);   // sends, then switches to RX by itself
      DW3000.setSenderID(MY_ID);

      stage = 0;
      answered++;
      if (PRINT_EXCHANGES) {
        Serial.print("[A");
        Serial.print(MY_ID);
        Serial.print("] answered agent ");
        Serial.println(agent);
      }
    } else {
      DW3000.standardRX();             // not for us (other anchor, other agent, beacon)
    }
  }

  // Exchange went quiet: drop it and listen again
  if (stage == 2 && millis() - stage_t0 > STEP_TIMEOUT_MS) {
    DW3000.forceTRXOff();
    DW3000.clearSystemStatus();
    DW3000.standardRX();
    stage = 0;
  }

  // Short heartbeat every 10 s, only while idle
  if (stage == 0 && millis() - last_report > 10000) {
    last_report = millis();
    Serial.print("[A");
    Serial.print(MY_ID);
    Serial.print("] alive, exchanges answered: ");
    Serial.println(answered);
  }
}
