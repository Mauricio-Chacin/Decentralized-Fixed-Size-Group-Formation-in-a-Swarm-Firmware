#include "DW3000.h"
#include <string.h>

/*
   BU04 agent identity + neighbour discovery + group formation (Gate 2 evidence).

   One sketch for every board. The ONLY line you change per board is MY_AGENT (1, 2 or 3).

   1. Static unique ID.  Every agent has a fixed UUIDv4 (RFC 4122) taken from the roster below. The same
      roster is stored in every board, so each agent knows the ID of all the others.
   2. Scanning.  Every board broadcasts a small UWB beacon (its UUID, a magic byte, a CRC) at a random
      interval of 100-200 ms and listens in between. Only beacons whose UUID is in the roster are accepted.
   3. Group formation.  A group is formed ONLY when the board hears exactly K-1 other agents
      (GROUP_K = 3, so exactly 2). With fewer, it keeps searching; with more, it does not form a group.
      When it forms, the group ID is the smallest UUID among the K members (byte-wise compare), so every
      member computes the same value without any further message. It is printed on the serial monitor
      (115200 baud).

   Assumption taken from the paper (Section III-B): the members form a clique, i.e. every agent hears
   every other agent. With a few boards on a desk this holds.

   Output examples:
     [SELF]  agent 2  uuid = C843F95C-...
     [PEER]  + 6B0AEAA4-...        (a roster agent was heard)
     [WAIT]  1 of 2 neighbours     (not exactly K-1 yet: no group)
     [GROUP] formed, K = 3
             group id : 6B0AEAA4-...
*/

// ---------------- configuration ----------------
#define MY_AGENT 1 // <-- CHANGE PER BOARD: 1, 2 or 3 (index in the roster below)
#define GROUP_K 2  // wanted group size. A group forms only with exactly K-1 neighbours.

#define BEACON_MIN_MS 100 // random beacon interval, avoids two boards always colliding
#define BEACON_MAX_MS 200
#define PEER_TIMEOUT_MS 2000 // an agent not heard for this long has left
#define GROUP_STABLE_MS 1000 // the neighbour count must stay unchanged this long before it is acted on
#define STATUS_PERIOD_MS 5000
#define LIB_VERBOSE 0 // 1 = library prints init / debug lines
// ------------------------------------------------

// Roster: the static UUIDv4 of every agent. Index 0 = Agent 1, 1 = Agent 2, 2 = Agent 3.
static const char *const ROSTER_STR[] = {
  "CC2B6621-F814-491F-8E88-830B8BE41670", // Agent 1
  "C843F95C-EE61-4099-B576-AE7C9CA80F75", // Agent 2
  "6B0AEAA4-FE4F-4C85-9E74-97A4BFE1734A", // Agent 3
};
#define N_AGENTS ((int)(sizeof(ROSTER_STR) / sizeof(ROSTER_STR[0])))
#define MAX_PEERS N_AGENTS

#define BEACON_MAGIC 0xA7
#define BEACON_VERSION 1
#define BEACON_PAYLOAD_LEN 22 // [0]=0 mode, [1]=magic, [2]=version, [3]=0, [4..19]=UUID, [20..21]=CRC16 (LE)

// ---------------- identity ----------------
static uint8_t my_uuid[16];
static uint8_t roster[N_AGENTS][16];

static int hexVal(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// "xxxxxxxx-xxxx-4xxx-yxxx-xxxxxxxxxxxx" -> 16 bytes. Returns false if the text is not a valid UUIDv4.
static bool parseUuid(const char *str, uint8_t out[16])
{
  int nib = 0;
  uint8_t cur = 0;
  int n = 0;
  for (const char *p = str; *p; p++) {
    if (*p == '-') continue;
    int v = hexVal(*p);
    if (v < 0 || n >= 16) return false;
    if ((nib++ & 1) == 0) cur = (uint8_t)(v << 4);
    else { out[n++] = (uint8_t)(cur | v); }
  }
  if (n != 16) return false;
  return ((out[6] & 0xF0) == 0x40) && ((out[8] & 0xC0) == 0x80); // version 4, variant 10xx
}

static int rosterIndexOf(const uint8_t *uuid)
{
  for (int i = 0; i < N_AGENTS; i++)
    if (memcmp(roster[i], uuid, 16) == 0) return i;
  return -1;
}

static void readChipUid(uint32_t uid[3])
{
#if defined(UID_BASE)
  volatile const uint32_t *p = (volatile const uint32_t *)UID_BASE; // 0x1FFFF7E8 on STM32F1, word aligned
  uid[0] = p[0]; uid[1] = p[1]; uid[2] = p[2];
#else
  uid[0] = 0x12345678UL; uid[1] = 0x9ABCDEF0UL; uid[2] = 0x0BADCAFEUL; // not an STM32: placeholder
#endif
}

static void printUuid(const uint8_t *u)
{
  for (int i = 0; i < 16; i++) {
    if (i == 4 || i == 6 || i == 8 || i == 10) Serial.print('-');
    if (u[i] < 0x10) Serial.print('0');
    Serial.print(u[i], HEX);
  }
}

static uint16_t crc16(const uint8_t *d, size_t n) // CRC-16/CCITT-FALSE
{
  uint16_t c = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    c ^= (uint16_t)((uint16_t)d[i] << 8);
    for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

// ---------------- radio: beacon out / in ----------------
static uint32_t rng_state = 1;
static uint32_t nextRandom() // xorshift32
{
  rng_state ^= rng_state << 13;
  rng_state ^= rng_state >> 17;
  rng_state ^= rng_state << 5;
  return rng_state;
}

static void buildBeacon(uint8_t *b) // b has 24 bytes
{
  memset(b, 0, 24);
  b[0] = 0x00; // library mode byte: standard frame
  b[1] = BEACON_MAGIC;
  b[2] = BEACON_VERSION;
  b[3] = 0x00;
  memcpy(b + 4, my_uuid, 16);
  uint16_t c = crc16(b + 1, 19);
  b[20] = (uint8_t)(c & 0xFF);
  b[21] = (uint8_t)(c >> 8);
}

static void loadBeaconIntoChip()
{
  uint8_t b[24];
  buildBeacon(b);
  for (int w = 0; w < 6; w++) { // little-endian words, the way the library writes registers
    uint32_t word = (uint32_t)b[4 * w] | ((uint32_t)b[4 * w + 1] << 8) |
                    ((uint32_t)b[4 * w + 2] << 16) | ((uint32_t)b[4 * w + 3] << 24);
    DW3000.write(TX_BUFFER_REG, 4 * w, word, 4);
  }
}

static void armRx()
{
  DW3000.forceTRXOff();
  DW3000.clearSystemStatus();
  DW3000.standardRX();
}

static void sendBeacon()
{
  DW3000.forceTRXOff();
  DW3000.clearSystemStatus(); // no stale TX-done flag
  DW3000.setFrameLength(BEACON_PAYLOAD_LEN);
  DW3000.standardTX();
  uint32_t t0 = micros();
  while (!DW3000.sentFrameSucc()) {
    if ((uint32_t)(micros() - t0) > 5000) break; // frame is ~0.3 ms on air
  }
}

// ---------------- peers and group ----------------
struct Peer {
  bool used;
  uint8_t uuid[16];
  uint32_t last_ms;
  uint32_t beacons;
};

static Peer peers[MAX_PEERS];
static uint32_t membership_gen = 0; // changes whenever an agent joins or leaves

static int findPeer(const uint8_t *uuid)
{
  for (int i = 0; i < MAX_PEERS; i++)
    if (peers[i].used && memcmp(peers[i].uuid, uuid, 16) == 0) return i;
  return -1;
}

// Validates a received 24-byte buffer and updates the peer table. Returns true if it was one of ours.
static bool handleBeaconBytes(const uint8_t *b, uint32_t now)
{
  if (b[1] != BEACON_MAGIC || b[2] != BEACON_VERSION) return false;
  uint16_t c = crc16(b + 1, 19);
  if (b[20] != (uint8_t)(c & 0xFF) || b[21] != (uint8_t)(c >> 8)) return false;

  const uint8_t *uuid = b + 4;
  if (memcmp(uuid, my_uuid, 16) == 0) {
    Serial.println("[ERROR] Another board is using the SAME agent number (MY_AGENT) as this one!");
    return false;
  }
  if (rosterIndexOf(uuid) < 0) return false; // not one of our agents: ignore

  int i = findPeer(uuid);
  if (i >= 0) {
    peers[i].last_ms = now;
    peers[i].beacons++;
    return true;
  }
  for (i = 0; i < MAX_PEERS; i++) {
    if (!peers[i].used) {
      peers[i].used = true;
      memcpy(peers[i].uuid, uuid, 16);
      peers[i].last_ms = now;
      peers[i].beacons = 1;
      membership_gen++;
      Serial.print("[PEER]  + ");
      printUuid(uuid);
      Serial.println();
      return true;
    }
  }
  Serial.println("[WARNING] Peer table full, agent ignored.");
  return true;
}

static void expirePeers(uint32_t now)
{
  for (int i = 0; i < MAX_PEERS; i++) {
    if (peers[i].used && (uint32_t)(now - peers[i].last_ms) > PEER_TIMEOUT_MS) {
      peers[i].used = false;
      membership_gen++;
      Serial.print("[PEER]  - ");
      printUuid(peers[i].uuid);
      Serial.println("  (not heard any more)");
    }
  }
}

// members[]: pointers to the UUIDs of this board and all live peers, sorted ascending (byte-wise).
// members[0] is the group ID: the smallest UUID.
static int collectMembers(const uint8_t *members[MAX_PEERS + 1])
{
  int n = 0;
  members[n++] = my_uuid;
  for (int i = 0; i < MAX_PEERS; i++) if (peers[i].used) members[n++] = peers[i].uuid;
  for (int a = 1; a < n; a++) { // insertion sort
    const uint8_t *key = members[a];
    int b = a - 1;
    while (b >= 0 && memcmp(members[b], key, 16) > 0) { members[b + 1] = members[b]; b--; }
    members[b + 1] = key;
  }
  return n;
}

static int countPeers()
{
  int n = 0;
  for (int i = 0; i < MAX_PEERS; i++) if (peers[i].used) n++;
  return n;
}

static uint32_t sig_seen_gen = 0xFFFFFFFFUL;
static uint32_t sig_since_ms = 0;
static uint32_t announced_gen = 0xFFFFFFFFUL;

static void announceGroup()
{
  int np = countPeers();
  Serial.println();
  if (np == GROUP_K - 1) {
    const uint8_t *members[MAX_PEERS + 1];
    int n = collectMembers(members);
    Serial.print("[GROUP] formed, K = ");
    Serial.println(GROUP_K);
    Serial.print("        group id : ");
    printUuid(members[0]);
    Serial.println(members[0] == my_uuid ? "   (smallest = this board)" : "   (smallest = another agent)");
    for (int i = 0; i < n; i++) {
      Serial.print("        member ");
      Serial.print(i + 1);
      Serial.print("  : ");
      printUuid(members[i]);
      if (members[i] == my_uuid) Serial.print("   <- this board");
      Serial.println();
    }
  } else if (np < GROUP_K - 1) {
    Serial.print("[WAIT]  ");
    Serial.print(np);
    Serial.print(" of ");
    Serial.print(GROUP_K - 1);
    Serial.println(" neighbours, no group (need exactly K-1)");
  } else {
    Serial.print("[WAIT]  ");
    Serial.print(np);
    Serial.print(" neighbours, more than K-1 = ");
    Serial.print(GROUP_K - 1);
    Serial.println(", no group");
  }
  Serial.println();
}

static void updateGroup(uint32_t now)
{
  if (membership_gen != sig_seen_gen) { // neighbour set just changed: start the stability timer
    sig_seen_gen = membership_gen;
    sig_since_ms = now;
  }
  if (announced_gen != sig_seen_gen && (uint32_t)(now - sig_since_ms) >= GROUP_STABLE_MS) {
    announced_gen = sig_seen_gen;
    announceGroup();
  }
}

// ---------------- setup / loop ----------------
static uint32_t next_beacon_ms = 0;
static uint32_t last_status_ms = 0;

static void scheduleBeacon(uint32_t now)
{
  next_beacon_ms = now + BEACON_MIN_MS + (nextRandom() % (BEACON_MAX_MS - BEACON_MIN_MS + 1));
}

void setup()
{
  Serial.begin(115200);

  uint32_t uid[3];
  readChipUid(uid);

  bool roster_ok = true;
  for (int i = 0; i < N_AGENTS; i++) if (!parseUuid(ROSTER_STR[i], roster[i])) roster_ok = false;
  if (!roster_ok || MY_AGENT < 1 || MY_AGENT > N_AGENTS || GROUP_K < 2 || GROUP_K > N_AGENTS) {
    Serial.println("[ERROR] Bad configuration: roster UUIDs, MY_AGENT (1..N) or GROUP_K (2..N).");
    while (true) delay(1000);
  }
  memcpy(my_uuid, roster[MY_AGENT - 1], 16);

  rng_state = uid[0] ^ uid[1] ^ uid[2] ^ micros() ^ 0x9E3779B9UL ^ ((uint32_t)MY_AGENT * 2654435761UL);
  if (rng_state == 0) rng_state = 1;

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
  DW3000.clearSystemStatus();
  DW3000.setVerbose(LIB_VERBOSE);

  loadBeaconIntoChip(); // the payload never changes, so it is written once

  Serial.println();
  Serial.println("> BU04 agent discovery / group formation <");
  Serial.print("[SELF]  agent ");
  Serial.print(MY_AGENT);
  Serial.print("  uuid = ");
  printUuid(my_uuid);
  Serial.println();
  Serial.print("[SELF]  chip UID = ");
  Serial.print(uid[0], HEX); Serial.print("-"); Serial.print(uid[1], HEX); Serial.print("-"); Serial.println(uid[2], HEX);
  Serial.print("[SELF]  K = ");
  Serial.print(GROUP_K);
  Serial.print(": a group forms with exactly ");
  Serial.print(GROUP_K - 1);
  Serial.println(" neighbours");
  Serial.println("[SCAN]  listening for other agents...");

  uint32_t now = millis();
  sig_since_ms = now;
  last_status_ms = now;
  scheduleBeacon(now);
  armRx();
}

void loop()
{
  uint32_t now = millis();

  if ((int32_t)(now - next_beacon_ms) >= 0) {
    sendBeacon();
    armRx(); // back to listening
    scheduleBeacon(millis());
  }

  int s = DW3000.receivedFrameSucc();
  if (s == 1) {
    uint8_t b[24];
    for (int w = 0; w < 6; w++) {
      uint32_t word = DW3000.read(RX_BUFFER_0_REG, 4 * w);
      b[4 * w] = (uint8_t)(word);
      b[4 * w + 1] = (uint8_t)(word >> 8);
      b[4 * w + 2] = (uint8_t)(word >> 16);
      b[4 * w + 3] = (uint8_t)(word >> 24);
    }
    handleBeaconBytes(b, millis());
    armRx();
  } else if (s == 2) {
    armRx(); // receiver error: listen again
  }

  now = millis();
  expirePeers(now);
  updateGroup(now);

  if ((uint32_t)(now - last_status_ms) >= STATUS_PERIOD_MS) {
    last_status_ms = now;
    int np = countPeers();
    Serial.print("[STATUS] t=");
    Serial.print(now / 1000);
    Serial.print("s neighbours=");
    Serial.print(np);
    Serial.print("/");
    Serial.print(GROUP_K - 1);
    if (np == GROUP_K - 1 && announced_gen == sig_seen_gen) {
      const uint8_t *members[MAX_PEERS + 1];
      collectMembers(members);
      Serial.print(" group id=");
      printUuid(members[0]);
    } else {
      Serial.print(" no group");
    }
    Serial.println();
  }
}