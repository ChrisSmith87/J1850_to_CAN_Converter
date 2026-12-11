/*
  C5 Corvette (GM Class 2 / J1850 VPW) sniffer + OBD-II poller
  ESP32 + XC68HC58 module (garnerm91/J1850) over SPI

  - Passively decodes and prints every frame on the bus (NEW / UPD).
  - Actively polls Mode 01 PID 0x0C (RPM) and 0x0D (vehicle speed).
  - Prints decoded RPM / speed every 250 ms.

  Serial monitor: 115200 baud.
  Test with the ENGINE RUNNING (RPM only reads non-zero then).
*/

#include <SPI.h>
#include "driver/twai.h"   // ESP32 built-in CAN (TWAI) controller

// ---------------- Pins (match your working sniffer) ----------------
#define CS_PIN    5
#define RST_PIN   4
#define SCK_PIN   18
#define MISO_PIN  19
#define MOSI_PIN  23

// ---------------- Options ----------------
#define SNIFF_ENABLE   1   // 1 = print frames seen on the bus
#define SNIFF_UPDATES  1   // 1 = also print changed payloads (noisy); 0 = only NEW frames
#define RAW_DEBUG      0   // 1 = print every raw "status/data" pair (find the real status codes)
// ---- CAN output to the AIM MXG ----
#define CAN_TX_PIN     GPIO_NUM_17   // TX2 pin, to transceiver TXD (D). (ESP32-WROVER/PSRAM boards cannot use GPIO16/17)
#define CAN_RX_PIN     GPIO_NUM_16   // RX2 pin, to transceiver RXD (R)
#define CAN_1MBPS      0             // 0 = 500 kbps (recommended), 1 = 1 Mbps
#define CAN_ID_ENGINE  0x600         // 11-bit ID of the engine frame (see layout in canTask)
#define CAN_ID_POWERTRAIN 0x602      // 11-bit ID of the third frame: trans temp and oil pressure (raw)
#define CAN_ID_CHASSIS 0x601         // 11-bit ID of the second frame: wheel speeds, brake, oil temp, battery
const uint32_t CAN_PERIOD_MS = 50;   // 20 Hz

// Brake pedal scaling: sensor volts -> percent. BRAKE_V_REST reads 0 %, BRAKE_V_MAX reads 90 % (from your Brake_Input log:
// about 0.61 V released and about 2.39 V at maximum pedal). Values beyond that extrapolate and clamp at 100 %.
// The battery broadcast is event driven (it only appears when the value changes or something wakes the module),
// so keep the last value this long before calling it stale and sending 0.
#define BATT_HOLD_MS   300000UL

#define BRAKE_V_REST   0.61f
#define BRAKE_V_MAX    2.39f
#define BRAKE_PCT_AT_MAX 90.0f

#define USE_BROADCAST_TPS 0          // 0 = throttle from polled PID 0x11 only. The broadcast (68 13 10 11) reads 0%
                                     // at closed throttle but PID 0x11 reads ~10%, so mixing them makes the value jump.
#define J1850_RPM      1             // 1 = read RPM from the J1850 bus (polled PID 0C + broadcast) and send it on CAN.
                                     // 0 = RPM comes from the tach wire elsewhere: no RPM polling, nothing decoded,
                                     //     CAN RPM bytes are sent as 0 and the RPM valid flag stays 0.
#define CAN_NO_ACK     0             // 1 = bench-test mode: transmit even when no other node acknowledges

// ---- Mode $2A channels from a third-party table (UNVERIFIED on a C5): wheel speeds, steering, brake pressure, oil temp ----
#define DPID_POLL      1             // 1 = poll them in the normal cycle and show a second status line. 0 = off (use 'd' for a one-shot probe)

#define PROBE_ENABLE   1   // 1 = run the PID probe once, after the PCM has answered ~20 requests (also: send 'p' in Serial Monitor)
#define SNIFF_TIMESTAMP 1  // 1 = prefix NEW/UPD lines with millis() so you can line them up with what you did
#define STATUS_PRINT   1   // 0 = hide the ">> RPM ..." status line (cleaner logs for sniff tests)
#define SNIFF_ID_FILTER 0x00   // only show frames whose 4th header byte (message ID) matches, e.g. 0x12 with source 0x60. 0x00 = all
#define SNIFF_SRC_FILTER 0x00  // only show frames from this source address (3rd header byte),
                               // e.g. 0x28 = EBCM/traction, 0x10 = PCM, 0x40 = BCM. 0x00 = show all

const uint32_t POLL_TIMEOUT_MS = 80;    // give up on a request after this long
const uint32_t POLL_MIN_GAP_MS = 5;     // pause between requests
const uint32_t FRAME_IDLE_US   = 5000;  // no new byte for this long = frame finished
const uint32_t VALUE_STALE_MS  = 500;   // show "--" if a value is older than this

// ---------------- SPI to the HC58 ----------------
// gapUs: settle time around chip select. Receive uses 50 us (as in your sniffer);
// transmit uses 1000 us to match the repo's write example (delay(1)).
void spiCycle(uint8_t b1, uint8_t b2, uint8_t &st, uint8_t &dat, uint16_t gapUs = 50) {
  SPI.beginTransaction(SPISettings(100000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS_PIN, LOW);
  delayMicroseconds(gapUs);
  st  = SPI.transfer(b1);
  dat = SPI.transfer(b2);
  delayMicroseconds(gapUs);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
}

// Second SPI byte is the chip command: 0x14 first byte, 0x04 middle, 0x0C last.
// The chip appends the CRC itself.
void sendFrame(const uint8_t *b, uint8_t n) {
  uint8_t s, d;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t cmd = (i == 0) ? 0x14 : (i == n - 1) ? 0x0C : 0x04;
    spiCycle(b[i], cmd, s, d, 1000);
  }
}

// ---------------- Poll state / cached values ----------------
const uint8_t PID_RPM = 0x0C;
const uint8_t PID_SPD = 0x0D;
const uint8_t PID_TPS = 0x11;
const uint8_t PID_CLT = 0x05;
// Poll codes 0xA0 and up are Mode $2A requests (see sendPollRequest), not Mode 01 PIDs.
const uint8_t DP_WHEEL = 0xA0;   // EBCM DPID 20: wheel speeds A B C D
const uint8_t DP_STEER = 0xA1;   // EBCM DPID 40: steering angle?
const uint8_t DP_BRAKE = 0xA2;   // EBCM DPID 41: brake pressure sensor voltage (byte F)
const uint8_t DP_OIL   = 0xA3;   // cluster DPID 12: oil temp? (byte B - 40)
const uint8_t DP_TRANS = 0xA4;   // PCM Mode 22 PID 1940: trans fluid temp (raw - 40 = C, probable)
const uint8_t DP_OILP  = 0xA5;   // PCM Mode 22 PID 115C: oil pressure (raw, scale UNKNOWN; about 25 = 0 psi)
#if J1850_RPM
  #define POLL_CORE PID_RPM, PID_SPD, PID_TPS, PID_RPM, PID_SPD, PID_TPS, PID_RPM, PID_CLT   // RPM x3, speed x2, TPS x2, coolant x1 per 8
#else
  #define POLL_CORE PID_SPD, PID_TPS, PID_SPD, PID_TPS, PID_CLT                              // no RPM polling: speed x2, TPS x2, coolant x1
#endif
#if DPID_POLL
const uint8_t pidList[] = { POLL_CORE, DP_WHEEL, DP_STEER, DP_BRAKE, DP_OIL, DP_TRANS, DP_OILP };
#else
const uint8_t pidList[] = { POLL_CORE };
#endif
uint8_t  dpFail[6] = {0, 0, 0, 0, 0, 0};          // consecutive timeouts per $2A item
uint32_t dpHoldoff[6] = {0, 0, 0, 0, 0, 0};       // do not ask again before this time (module not answering)
const uint8_t PID_COUNT = sizeof(pidList);

uint8_t  pidIdx = 0;
bool     awaiting = false;
uint8_t  awaitPid = 0;
uint32_t reqMs = 0;
uint32_t lastDoneMs = 0;

float    rpm = 0;      uint32_t rpmMs = 0;
float    tpsPct = 0;   uint32_t tpsMs = 0;
float    cltC = 0;     uint32_t cltMs = 0;
uint8_t  wheelRaw[4] = {0, 0, 0, 0}; uint32_t wheelMs = 0;
float    brakeV = 0;   uint32_t brakeMs = 0;
int16_t  steerCD = 0, steerEF = 0; uint8_t steerRaw[6] = {0, 0, 0, 0, 0, 0}; uint32_t steerMs = 0;
uint8_t  oilA = 0, oilB = 0; uint32_t oilMs = 0;
float    battV = 0;    uint32_t battMs = 0;   // from broadcast A8 73 60 08 (16-bit / 100), UNVERIFIED scale
uint8_t  dpRaw[6][6] = {{0}}; uint8_t dpRawLen[6] = {0, 0, 0, 0, 0, 0}; uint32_t dpSeen[6] = {0, 0, 0, 0, 0, 0};
uint8_t  transRaw = 0, oilPRaw = 0; uint32_t transMs = 0, oilPMs = 0;   // Mode 22 values, raw   // last raw bytes of each $2A item
uint32_t canSent = 0, canFail = 0;
uint16_t speedKph = 0; uint32_t spdMs = 0;
bool     probeActive = false;
bool     scanActive = false;
bool     dpidActive = false;
uint8_t  scanTarget = 0;
uint32_t okCount = 0, timeoutCount = 0, errCount = 0, txOkCount = 0;

// ---------------- Sniffer database ----------------
#define MAX_MSGS 128
struct Msg {
  uint8_t key[5];
  uint8_t keyLen;
  uint8_t payload[32];
  uint8_t payloadLen;
  bool used;
};
Msg msgs[MAX_MSGS];

void printHex(const uint8_t *b, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) Serial.printf("%02X ", b[i]);
}

void printTs() {
#if SNIFF_TIMESTAMP
  Serial.printf("%8lu ", (unsigned long)millis());
#endif
}

void sniff(const uint8_t *f, uint8_t n) {
  if (n < 4) return;
  // Mode 01 replies carry the PID in byte 4, so include it in the key
  uint8_t keyLen = (f[3] == 0x41 && n >= 5) ? 5 : 4;
  uint8_t pl = n - keyLen;
  if (pl > 32) pl = 32;

  int freeSlot = -1;
  for (int i = 0; i < MAX_MSGS; i++) {
    if (!msgs[i].used) { if (freeSlot < 0) freeSlot = i; continue; }
    if (msgs[i].keyLen == keyLen && memcmp(msgs[i].key, f, keyLen) == 0) {
      bool changed = (msgs[i].payloadLen != pl) ||
                     (memcmp(msgs[i].payload, f + keyLen, pl) != 0);
      if (changed) {
        memcpy(msgs[i].payload, f + keyLen, pl);
        msgs[i].payloadLen = pl;
#if SNIFF_UPDATES
        printTs(); Serial.print("UPD  "); printHex(f, keyLen); Serial.print("| ");
        printHex(f + keyLen, pl); Serial.println();
#endif
      }
      return;
    }
  }
  if (freeSlot >= 0) {
    Msg &m = msgs[freeSlot];
    m.used = true;
    m.keyLen = keyLen;
    memcpy(m.key, f, keyLen);
    m.payloadLen = pl;
    memcpy(m.payload, f + keyLen, pl);
    printTs(); Serial.print("NEW  "); printHex(f, keyLen); Serial.print("| ");
    printHex(f + keyLen, pl); Serial.println();
  }
}

// ---------------- Mode $2A DPID decode helpers ----------------
// Candidate decodes taken from a third-party table. UNVERIFIED on a C5: print raw bytes, then compare with what you do to the car.
void decodeDpid(uint8_t module, uint8_t dpid, const uint8_t *d, uint8_t n) {
  if (module == 0x28 && dpid == 0x20 && n >= 4) {
    Serial.printf("    wheel speed raw FL %u FR %u RL %u RR %u  (table says divide by 3.6: %.1f %.1f %.1f %.1f)\n",
                  d[0], d[1], d[2], d[3], d[0] / 3.6f, d[1] / 3.6f, d[2] / 3.6f, d[3] / 3.6f);
  } else if (module == 0x28 && dpid == 0x41 && n >= 6) {
    Serial.printf("    brake pressure sensor %.2f V  (byte F x 5/255)\n", d[5] * 5.0f / 255.0f);
  } else if (module == 0x28 && dpid == 0x40 && n >= 6) {
    int16_t cd = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    int16_t ef = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    Serial.printf("    steering candidates (signed 16-bit / 4): bytes C-D = %.2f, bytes E-F = %.2f  (turn the wheel: the pair that follows it is the one)\n",
                  cd / 4.0f, ef / 4.0f);
  } else if (module == 0x60 && dpid == 0x12 && n >= 2) {
    Serial.printf("    byte A = %u, oil temp candidate = %d C  (byte B - 40)\n", d[0], (int)d[1] - 40);
  }
}

// ---------------- Frame handling ----------------
void handleFrame(const uint8_t *f, uint8_t n) {
  // Battery voltage broadcast: A8 73 60 08 <hi> <lo>, volts = 16-bit / 100 (sanity-limited to 6-18 V)
  for (uint8_t i = 0; i + 5 < n; i++) {
    if (f[i] == 0xA8 && f[i + 1] == 0x73 && f[i + 2] == 0x60 && f[i + 3] == 0x08) {
      float v = (((uint16_t)f[i + 4] << 8) | f[i + 5]) / 100.0f;
      if (v >= 6.0f && v <= 18.0f) { battV = v; battMs = millis(); }
    }
  }
  // Scan the whole buffer for replies, so frames that ran together still decode.
  for (uint8_t i = 0; i + 4 < n; i++) {
    if (f[i] != 0x48 || f[i + 1] != 0x6B) continue;

    // Positive reply: 48 6B <ECU> 41 <PID> <data...>
    if (f[i + 3] == 0x41) {
      uint8_t pid = f[i + 4];
      if (J1850_RPM && pid == PID_RPM && i + 6 < n) {
        rpm = ((f[i + 5] << 8) | f[i + 6]) / 4.0f;
        rpmMs = millis();
        okCount++;
        if (awaiting && awaitPid == PID_RPM) { awaiting = false; lastDoneMs = millis(); }
      } else if (pid == PID_SPD && i + 5 < n) {
        speedKph = f[i + 5];
        spdMs = millis();
        okCount++;
        if (awaiting && awaitPid == PID_SPD) { awaiting = false; lastDoneMs = millis(); }
      } else if (pid == PID_CLT && i + 5 < n) {
        cltC = (int)f[i + 5] - 40;
        cltMs = millis();
        okCount++;
        if (awaiting && awaitPid == PID_CLT) { awaiting = false; lastDoneMs = millis(); }
      } else if (pid == PID_TPS && i + 5 < n) {
        tpsPct = f[i + 5] * 100.0f / 255.0f;
        tpsMs = millis();
        okCount++;
        if (awaiting && awaitPid == PID_TPS) { awaiting = false; lastDoneMs = millis(); }
      } else if ((pid == 0x00 || pid == 0x20 || pid == 0x40 || pid == 0x60) && i + 8 < n) {
        // Supported-PID bitmask: 4 bytes, MSB of the first byte = PID (pid+1)
        Serial.printf("  SUPPORTED PIDs %02X-%02X:", pid + 1, pid + 0x20);
        for (uint8_t b = 0; b < 32; b++)
          if (f[i + 5 + b / 8] & (0x80 >> (b % 8))) Serial.printf(" %02X", pid + 1 + b);
        Serial.println();
      }
    }
    // Negative reply: 48 6B <ECU> 7F 01 <code>  (21 = busy, 11 = mode not supported, ...)
    else if (f[i + 3] == 0x7F && f[i + 4] == 0x01 && i + 5 < n) {
      errCount++;
      Serial.printf("PCM ERROR code %02X (21=busy, 11=mode unsupported, 12=bad format)\n", f[i + 5]);
      if (awaiting) { awaiting = false; lastDoneMs = millis(); }
    }
  }

#if DPID_POLL
  // Mode 22 replies from the PCM: 6C F1 10 62 <hi> <lo> <value>
  for (uint8_t i = 0; i + 6 < n; i++) {
    if (f[i] != 0x6C || f[i + 1] != 0xF1 || f[i + 2] != 0x10 || f[i + 3] != 0x62) continue;
    uint8_t code = 0;
    if (f[i + 4] == 0x19 && f[i + 5] == 0x40) { transRaw = f[i + 6]; transMs = millis(); code = DP_TRANS; }
    else if (f[i + 4] == 0x11 && f[i + 5] == 0x5C) { oilPRaw = f[i + 6]; oilPMs = millis(); code = DP_OILP; }
    if (code) {
      okCount++;
      uint8_t k = code - 0xA0;
      dpRawLen[k] = 1; dpRaw[k][0] = f[i + 6];
      dpSeen[k] = millis(); dpFail[k] = 0; dpHoldoff[k] = 0;
      if (awaiting && awaitPid == code) { awaiting = false; lastDoneMs = millis(); }
    }
  }
  // Mode $2A replies: 6C F1 <module> 6A <DPID> <data...>
  for (uint8_t i = 0; i + 4 < n; i++) {
    if (f[i + 1] != 0xF1 || f[i + 3] != 0x6A) continue;
    uint8_t module = f[i + 2], dpid = f[i + 4];
    const uint8_t *d = f + i + 5;
    uint8_t dn = n - i - 5;
    uint32_t tnow = millis();
    uint8_t code = 0;
    if (module == 0x28 && dpid == 0x20 && dn >= 4) {
      memcpy(wheelRaw, d, 4); wheelMs = tnow; code = DP_WHEEL;
    } else if (module == 0x28 && dpid == 0x41 && dn >= 6) {
      brakeV = d[5] * 5.0f / 255.0f; brakeMs = tnow; code = DP_BRAKE;
    } else if (module == 0x28 && dpid == 0x40 && dn >= 6) {
      memcpy(steerRaw, d, 6);
      steerCD = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
      steerEF = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
      steerMs = tnow; code = DP_STEER;
    } else if (module == 0x60 && dpid == 0x12 && dn >= 2) {
      oilA = d[0]; oilB = d[1]; oilMs = tnow; code = DP_OIL;
    }
    if (code) {
      okCount++;
      uint8_t k = code - 0xA0;
      dpRawLen[k] = dn < 6 ? dn : 6;
      memcpy(dpRaw[k], d, dpRawLen[k]);
      dpSeen[k] = tnow;
      dpFail[k] = 0; dpHoldoff[k] = 0;
      if (awaiting && awaitPid == code) { awaiting = false; lastDoneMs = tnow; }
    }
  }
#endif

  // Passive broadcasts: free extra updates (identified by sniffing a C5; they only fire on change)
  if (J1850_RPM && n >= 6 && f[0] == 0x88 && f[1] == 0x1B && f[2] == 0x10 && f[3] == 0x10) {   // RPM x4
    rpm = (((uint16_t)f[4] << 8) | f[5]) / 4.0f; rpmMs = millis();
  }
#if USE_BROADCAST_TPS
  if (n >= 5 && f[0] == 0x68 && f[1] == 0x13 && f[2] == 0x10 && f[3] == 0x11) {   // throttle 0-255
    tpsPct = f[4] * 100.0f / 255.0f; tpsMs = millis();
  }
#endif
  if (n >= 5 && f[0] == 0x68 && f[1] == 0x49 && f[2] == 0x10 && f[3] == 0x10) {   // coolant, value - 40 = C
    cltC = (int)f[4] - 40; cltMs = millis();
  }

  // Echo of our own requests: 68 6A F1 ... (Mode 01) or 6C 10 F1 ... (Mode 22)
  bool ourEcho = (n >= 3 && f[2] == 0xF1 && (f[0] == 0x68 || f[0] == 0x6C));

  if (dpidActive && !ourEcho) {           // during a DPID probe, show Mode $2A replies (6A) and refusals (7F)
    for (uint8_t i = 0; i + 4 < n; i++) {
      if (f[i + 1] != 0xF1) continue;
      if (f[i + 3] == 0x6A) {
        Serial.printf("  DPID reply from %02X, DPID %02X, data: ", f[i + 2], f[i + 4]);
        printHex(f + i + 5, n - i - 5); Serial.println();
        decodeDpid(f[i + 2], f[i + 4], f + i + 5, n - i - 5);
      } else if (f[i + 3] == 0x7F && i + 5 < n) {
        Serial.printf("  refused by %02X: mode %02X code %02X\n", f[i + 2], f[i + 4], f[i + 5]);
      }
    }
  }
  if (scanActive && !ourEcho) {           // during a scan, show only positive Mode 22 replies
    for (uint8_t i = 0; i + 3 < n; i++)
      if (f[i + 1] == 0xF1 && f[i + 2] == scanTarget && f[i + 3] == 0x62) {
        Serial.print("  HIT "); printHex(f + i, n - i); Serial.println();
      }
  }
  if (probeActive && !ourEcho) {          // during a probe, print every raw frame heard
    Serial.print("  RX "); printHex(f, n); Serial.println();
  }
#if SNIFF_ENABLE
  bool srcOk = ((SNIFF_SRC_FILTER == 0x00) || (n >= 3 && f[2] == SNIFF_SRC_FILTER)) &&
               ((SNIFF_ID_FILTER == 0x00) || (n >= 4 && f[3] == SNIFF_ID_FILTER));
  if (!probeActive && !ourEcho && srcOk) sniff(f, n);
#endif
}

// ---------------- Receive pump ----------------
uint8_t  frame[64];
uint8_t  frameLen = 0;
uint32_t lastByteUs = 0;

void endFrame() {
  if (frameLen > 0) handleFrame(frame, frameLen);
  frameLen = 0;
}

void pumpRx() {
  uint8_t st, d;
  spiCycle(0x00, 0x02, st, d);

  // Status decoding (worked out from raw logs on a C5, not from the datasheet):
  //   00 / 03 / 10 / 13        -> nothing new; the data byte is a stale repeat, ignore it
  //   bit7 set AND bit6/bit5   -> end-of-frame marker (A0, C0, D0, E0, A3, C3, D3, E3, F3).
  //                               Its data byte is 0x30 after our own transmitted frame
  //                               (looks like "TX ok") and 0x00 after a received frame.
  //   anything else            -> a fresh data byte (20, 40, 50, 80, 23, 43, 53, 83 ...)
  if (st == 0x00 || st == 0x03 || st == 0x10 || st == 0x13) {
    // nothing new
  } else if ((st & 0x80) && (st & 0x60)) {
    if (d == 0x30) txOkCount++;
    endFrame();
  } else {
#if RAW_DEBUG
    Serial.printf("ST %02X DATA %02X\n", st, d);
#endif
    if (frameLen < sizeof(frame)) frame[frameLen++] = d;
    lastByteUs = micros();
  }

  // Fallback: if no end marker shows, close the frame after a short idle gap
  if (frameLen > 0 && (micros() - lastByteUs) > FRAME_IDLE_US) endFrame();
}

// ---------------- Polling scheduler (non-blocking) ----------------
// Sends one poll request. Codes below 0xA0 are Mode 01 PIDs; 0xA0 and up are read-only Mode $2A one-shot requests.
void sendPollRequest(uint8_t code) {
  if (code == DP_TRANS || code == DP_OILP) {
    uint8_t pid_hi = (code == DP_TRANS) ? 0x19 : 0x11, pid_lo = (code == DP_TRANS) ? 0x40 : 0x5C;
    uint8_t req[7] = { 0x6C, 0x10, 0xF1, 0x22, pid_hi, pid_lo, 0x01 };   // Mode 22 to the PCM, 01 = data rate
    sendFrame(req, 7);
  } else if (code >= 0xA0) {
    uint8_t module = (code == DP_OIL) ? 0x60 : 0x28;
    uint8_t dpid = (code == DP_WHEEL) ? 0x20 : (code == DP_STEER) ? 0x40 : (code == DP_BRAKE) ? 0x41 : 0x12;
    uint8_t req[6] = { 0x6C, module, 0xF1, 0x2A, 0x01, dpid };   // 01 = data rate (single reply)
    sendFrame(req, 6);
  } else {
    uint8_t req[5] = { 0x68, 0x6A, 0xF1, 0x01, code };           // Mode 01, functional, from scan tool
    sendFrame(req, 5);
  }
}

void pollTask() {
  uint32_t now = millis();

  if (awaiting && (now - reqMs) > POLL_TIMEOUT_MS) {
    awaiting = false;
    lastDoneMs = now;
    if (awaitPid >= 0xA0) {
      uint8_t k = awaitPid - 0xA0;                       // a $2A item that did not answer
      if (++dpFail[k] >= 3) dpHoldoff[k] = now + 10000;  // back off 10 s so it does not slow the real channels
    } else {
      timeoutCount++;
    }
  }

  if (!awaiting && (now - lastDoneMs) >= POLL_MIN_GAP_MS) {
    uint8_t code = 0;
    for (uint8_t k = 0; k < PID_COUNT; k++) {
      uint8_t cand = pidList[pidIdx];
      pidIdx = (pidIdx + 1) % PID_COUNT;
      if (cand >= 0xA0 && now < dpHoldoff[cand - 0xA0]) continue;   // backing off
      code = cand;
      break;
    }
    if (!code) return;

    sendPollRequest(code);
    awaitPid = code;
    awaiting = true;
    reqMs = millis();
  }
}

// ---------------- PID probe ----------------
// Sends a list of requests one at a time and prints every raw frame heard for 250 ms after each.
// Mode 01 replies look like  48 6B 10 41 <PID> <data...>
// Mode 22 replies look like  <hdr> F1 10 62 <PIDhi> <PIDlo> <data...>   (expect 4C F1 10 62 ...)
// A refusal looks like       ... 7F <mode> <code>
struct Probe { uint8_t len; uint8_t b[8]; const char *name; };
const Probe probes[] = {
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x00}, "M01 supported PIDs 01-20"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x20}, "M01 supported PIDs 21-40"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x40}, "M01 supported PIDs 41-60"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x60}, "M01 supported PIDs 61-80"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x05}, "M01 05 coolant temp (A-40 C)"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x11}, "M01 11 throttle position (A*100/255 %)"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x0B}, "M01 0B intake manifold pressure (A kPa)"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x0F}, "M01 0F intake air temp (A-40 C)"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x2F}, "M01 2F fuel level (A*100/255 %)"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x42}, "M01 42 module voltage ((256A+B)/1000 V)"},
  {5, {0x68, 0x6A, 0xF1, 0x01, 0x5C}, "M01 5C oil temp (A-40 C)"},
  {7, {0x6C, 0x10, 0xF1, 0x22, 0x19, 0x40, 0x01}, "M22 1940 trans fluid temp (with data-rate byte 01)"},
  {7, {0x6C, 0x10, 0xF1, 0x22, 0x11, 0x5C, 0x01}, "M22 115C oil pressure (with data-rate byte 01)"},
};
const uint8_t PROBE_COUNT = sizeof(probes) / sizeof(probes[0]);

void runProbe() {
  Serial.println("---- PROBE START ----");
  probeActive = true;
  awaiting = false;
  for (uint8_t i = 0; i < PROBE_COUNT; i++) {
    Serial.printf("PROBE %s\n", probes[i].name);
    sendFrame(probes[i].b, probes[i].len);
    uint32_t t0 = millis();
    while (millis() - t0 < 250) pumpRx();
    endFrame();
  }
  probeActive = false;
  lastDoneMs = millis();
  Serial.println("---- PROBE END ----");
}

// ---------------- Mode 22 scan (read-only) ----------------
// Asks one module for Mode 22 (read data) PIDs in a range and prints every positive reply.
// Reply format: 6C F1 <module> 62 <PIDhi> <PIDlo> <data...>
// Only Mode 22 reads are sent. Do this parked, ignition on, and never send other modes to a brake module.
#define SCAN_TARGET 0x28      // 0x28 = EBCM/traction, 0x10 = PCM, 0x40 = BCM
#define SCAN_FIRST  0x0000
#define SCAN_LAST   0x00FF    // ~25 s per 256 PIDs; edit and re-send 's' to try other ranges (e.g. 0x1000-0x10FF)

void runScan() {
  Serial.printf("---- SCAN module %02X Mode 22 PIDs %04X-%04X ----\n", SCAN_TARGET, SCAN_FIRST, SCAN_LAST);
  scanActive = true;
  scanTarget = SCAN_TARGET;
  awaiting = false;
  for (uint32_t p = SCAN_FIRST; p <= SCAN_LAST; p++) {
    uint8_t req[7] = {0x6C, (uint8_t)SCAN_TARGET, 0xF1, 0x22, (uint8_t)(p >> 8), (uint8_t)(p & 0xFF), 0x01};  // 01 = data-rate byte GM expects
    sendFrame(req, 7);
    uint32_t t0 = millis();
    while (millis() - t0 < 80) pumpRx();
    endFrame();
  }
  scanActive = false;
  lastDoneMs = millis();
  Serial.println("---- SCAN END ----");
}

// ---------------- CAN output (TWAI) ----------------
void canBegin() {
#if CAN_NO_ACK
  const twai_mode_t canMode = TWAI_MODE_NO_ACK;
#else
  const twai_mode_t canMode = TWAI_MODE_NORMAL;
#endif
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, canMode);
  g.tx_queue_len = 4;
#if CAN_1MBPS
  twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
#else
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
#endif
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) { Serial.println("CAN: driver install failed"); return; }
  if (twai_start() != ESP_OK) { Serial.println("CAN: start failed"); return; }
  Serial.println("CAN started");
}

// Engine frame, ID CAN_ID_ENGINE, 8 bytes, 20 Hz, big-endian (Motorola) multi-byte values:
//   bytes 0-1  RPM            unsigned 16-bit   raw x 1      = rpm
//   byte  2    Speed          unsigned 8-bit    raw x 1      = km/h
//   byte  3    Throttle       unsigned 8-bit    raw x 0.5    = %
//   byte  4    Coolant temp   unsigned 8-bit    raw - 40     = deg C
//   byte  5    Valid flags    bit0 RPM, bit1 speed, bit2 throttle, bit3 coolant (1 = fresh)
//   bytes 6-7  Counter        unsigned 16-bit   increments every frame (watch for stalls)
void canTask() {
  static uint32_t last = 0;
  static uint16_t counter = 0;
  uint32_t now = millis();
  if (now - last < CAN_PERIOD_MS) return;
  last = now;

  // keep the controller alive if the bus is unplugged or the MXG is off
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK) {
    if (st.state == TWAI_STATE_BUS_OFF) { twai_initiate_recovery(); return; }
    if (st.state == TWAI_STATE_STOPPED) twai_start();
  }

  const uint32_t FRESH_MS = 1000;
  bool vR = J1850_RPM && rpmMs && now - rpmMs < FRESH_MS;   // J1850_RPM 0: always invalid, RPM sent as 0
  bool vS = spdMs && now - spdMs < FRESH_MS;
  bool vT = tpsMs && now - tpsMs < FRESH_MS;
  bool vC = cltMs && now - cltMs < 5000;

  uint16_t rpmRaw = vR ? (uint16_t)(rpm + 0.5f) : 0;
  uint8_t  spd = vS ? (uint8_t)min<uint16_t>(speedKph, 255) : 0;
  uint8_t  thr = vT ? (uint8_t)constrain((int)(tpsPct * 2.0f + 0.5f), 0, 200) : 0;
  uint8_t  clt = vC ? (uint8_t)constrain((int)cltC + 40, 0, 255) : 0;

  twai_message_t m = {};
  m.identifier = CAN_ID_ENGINE;
  m.data_length_code = 8;
  m.data[0] = rpmRaw >> 8;
  m.data[1] = rpmRaw & 0xFF;
  m.data[2] = spd;
  m.data[3] = thr;
  m.data[4] = clt;
  m.data[5] = (vR ? 1 : 0) | (vS ? 2 : 0) | (vT ? 4 : 0) | (vC ? 8 : 0);
  m.data[6] = counter >> 8;
  m.data[7] = counter & 0xFF;
  counter++;

  if (twai_transmit(&m, 0) == ESP_OK) canSent++; else canFail++;   // non-blocking: never stalls the VPW side

  // Chassis frame, ID CAN_ID_CHASSIS, 8 bytes, same rate:
  //   bytes 0-3  Wheel speed FL FR RL RR  unsigned 8-bit each   raw (table says /3.6 = mph; scale UNVERIFIED)
  //   byte  4    Brake pedal              unsigned 8-bit        raw x 0.5 = % (0 % at rest, 90 % at max pedal voltage)
  //   byte  5    Engine oil temp          unsigned 8-bit        raw - 40 = deg C (UNVERIFIED)
  //   byte  6    Battery voltage          unsigned 8-bit        raw x 0.1 = V (UNVERIFIED)
  //   byte  7    Valid flags              bit0 wheels, bit1 brake, bit2 oil, bit3 battery (1 = fresh)
  bool vW = wheelMs && now - wheelMs < 2000;
  bool vB = brakeMs && now - brakeMs < 2000;
  bool vO = oilMs && now - oilMs < 5000;
  bool vV = battMs && now - battMs < BATT_HOLD_MS;
  float bp = (brakeV - BRAKE_V_REST) * BRAKE_PCT_AT_MAX / (BRAKE_V_MAX - BRAKE_V_REST);
  twai_message_t c = {};
  c.identifier = CAN_ID_CHASSIS;
  c.data_length_code = 8;
  for (uint8_t k = 0; k < 4; k++) c.data[k] = vW ? wheelRaw[k] : 0;
  c.data[4] = vB ? (uint8_t)constrain((int)(bp * 2.0f + 0.5f), 0, 200) : 0;
  c.data[5] = vO ? (uint8_t)constrain((int)oilB, 0, 255) : 0;
  c.data[6] = vV ? (uint8_t)constrain((int)(battV * 10.0f + 0.5f), 0, 255) : 0;
  c.data[7] = (vW ? 1 : 0) | (vB ? 2 : 0) | (vO ? 4 : 0) | (vV ? 8 : 0);
  if (twai_transmit(&c, 0) == ESP_OK) canSent++; else canFail++;

  // Powertrain frame, ID CAN_ID_POWERTRAIN, 8 bytes, same rate:
  //   byte 0  Trans fluid temp   raw - 40 = deg C (probable, unverified)
  //   byte 1  Oil pressure       raw value from the PCM; scale UNKNOWN (about 25 = 0 psi, 98 at warm idle reading)
  //   byte 2  Valid flags        bit0 trans temp, bit1 oil pressure (1 = fresh)
  //   bytes 3-7 reserved (0)
  bool vTr = transMs && now - transMs < 5000;
  bool vOP = oilPMs && now - oilPMs < 2000;
  twai_message_t pt = {};
  pt.identifier = CAN_ID_POWERTRAIN;
  pt.data_length_code = 8;
  pt.data[0] = vTr ? transRaw : 0;
  pt.data[1] = vOP ? oilPRaw : 0;
  pt.data[2] = (vTr ? 1 : 0) | (vOP ? 2 : 0);
  if (twai_transmit(&pt, 0) == ESP_OK) canSent++; else canFail++;

}

// Prints the CAN controller state and error counters (send 'c' in the Serial Monitor)
void printCanStatus() {
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) { Serial.println("CAN: could not read status"); return; }
  const char *name = st.state == TWAI_STATE_RUNNING ? "RUNNING" :
                     st.state == TWAI_STATE_BUS_OFF ? "BUS-OFF" :
                     st.state == TWAI_STATE_RECOVERING ? "RECOVERING" : "STOPPED";
  Serial.printf("CAN state %s | tx queued %lu | tx errors %lu | tx failed %lu | arb lost %lu | bus errors %lu\n",
                name, (unsigned long)st.msgs_to_tx, (unsigned long)st.tx_error_counter,
                (unsigned long)st.tx_failed_count, (unsigned long)st.arb_lost_count,
                (unsigned long)st.bus_error_count);
  Serial.println("  healthy = RUNNING, queued 0, errors 0. Errors climbing to 128+ / BUS-OFF = nobody is acknowledging");
  Serial.println("  (wrong bitrate, no termination, CAN-H/L swapped, or the MXG CAN input is off).");
  if (st.msgs_to_tx > 0 && st.tx_error_counter == 0 && st.bus_error_count == 0)
    Serial.println("  HINT: frames are queued but the controller has not even tried to send (no errors counted). It does not see an\n"
                   "  idle bus: check transceiver power, that its RXD pin reads ~3.3 V when idle, and the TX/RX GPIO wiring.");
}

// ---------------- Mode $2A DPID probe (read-only, one-shot) ----------------
// Request: 6C <module> F1 2A 01 <DPID>   (01 = data rate; the table we are testing uses it for a single reply)
// Reply:   6C F1 <module> 6A <DPID> <up to 6 data bytes>
// Run parked with the ignition on. Only Mode $2A reads are sent.
struct DpidReq { uint8_t module; uint8_t dpid; const char *name; };
const DpidReq dpidReqs[] = {
  {0x28, 0x20, "EBCM DPID 20: wheel speeds (FL FR RL RR?)"},
  {0x28, 0x40, "EBCM DPID 40: steering angle?"},
  {0x28, 0x41, "EBCM DPID 41: brake pressure voltage?"},
  {0x60, 0x12, "Cluster DPID 12: oil temp?"},
};

void runDpidProbe() {
  Serial.println("---- DPID PROBE (Mode $2A, rate 01, read-only) ----");
  dpidActive = true;
  awaiting = false;
  for (uint8_t i = 0; i < sizeof(dpidReqs) / sizeof(dpidReqs[0]); i++) {
    Serial.printf("REQUEST %s\n", dpidReqs[i].name);
    uint8_t req[6] = {0x6C, dpidReqs[i].module, 0xF1, 0x2A, 0x01, dpidReqs[i].dpid};
    sendFrame(req, 6);
    uint32_t t0 = millis();
    while (millis() - t0 < 300) pumpRx();
    endFrame();
  }
  dpidActive = false;
  lastDoneMs = millis();
  Serial.println("---- DPID PROBE END ----");
}

// ---------------- Status line ----------------
void printStatus() {
  static uint32_t last = 0;
  if (!STATUS_PRINT) return;
  if (millis() - last < 250) return;
  last = millis();

  uint32_t now = millis();
  char r[12], s[20], t[12], cl[12];
  if (!J1850_RPM) snprintf(r, sizeof(r), "off");
  else if (rpmMs && now - rpmMs < VALUE_STALE_MS) snprintf(r, sizeof(r), "%4.0f", rpm);
  else snprintf(r, sizeof(r), " --");
  if (spdMs && now - spdMs < VALUE_STALE_MS)
    snprintf(s, sizeof(s), "%3u kph (%2u mph)", speedKph, (unsigned)(speedKph * 0.621371f + 0.5f));
  else snprintf(s, sizeof(s), " --");

  if (tpsMs && now - tpsMs < VALUE_STALE_MS) snprintf(t, sizeof(t), "%3.0f%%", tpsPct);
  else snprintf(t, sizeof(t), " --");

  if (cltMs && now - cltMs < 5000) snprintf(cl, sizeof(cl), "%3.0fC", cltC);
  else snprintf(cl, sizeof(cl), " --");

  Serial.printf(">> RPM %s | SPD %s | TPS %s | CLT %s | ok %lu timeouts %lu errors %lu txOk %lu | can %lu/%lu\n",
                r, s, t, cl, (unsigned long)okCount, (unsigned long)timeoutCount,
                (unsigned long)errCount, (unsigned long)txOkCount,
                (unsigned long)canSent, (unsigned long)canFail);

#if DPID_POLL
  // Second line: the unverified Mode $2A channels. "--" = no recent reply.
  char wh[40], br[16], stc[40], oil[24];
  if (wheelMs && now - wheelMs < 2000) snprintf(wh, sizeof(wh), "%3u %3u %3u %3u", wheelRaw[0], wheelRaw[1], wheelRaw[2], wheelRaw[3]);
  else snprintf(wh, sizeof(wh), "--");
  if (brakeMs && now - brakeMs < 2000) snprintf(br, sizeof(br), "%.2fV", brakeV);
  else snprintf(br, sizeof(br), "--");
  if (steerMs && now - steerMs < 2000) snprintf(stc, sizeof(stc), "CD %+.1f EF %+.1f", steerCD / 4.0f, steerEF / 4.0f);
  else snprintf(stc, sizeof(stc), "--");
  if (oilMs && now - oilMs < 5000) snprintf(oil, sizeof(oil), "%dC (A=%u)", (int)oilB - 40, oilA);
  else snprintf(oil, sizeof(oil), "--");
  char bt[12];
  if (battMs && now - battMs < BATT_HOLD_MS) snprintf(bt, sizeof(bt), "%.2fV", battV); else snprintf(bt, sizeof(bt), "--");
  float bpp = (brakeV - BRAKE_V_REST) * BRAKE_PCT_AT_MAX / (BRAKE_V_MAX - BRAKE_V_REST);
  if (brakeMs && now - brakeMs < 2000) snprintf(br, sizeof(br), "%.2fV %.0f%%", brakeV, bpp);
  Serial.printf("   batt %s\n", bt);
  Serial.printf("   2A?: wheels FL FR RL RR %s | brake %s | steer %s | oil %s\n", wh, br, stc, oil);

  // Third line: the raw data bytes (A B C D E F) of each item, so unknown fields can be worked out from what changes.
  char tb[24], ob[16];
  char raw[4][24];
  for (uint8_t k = 0; k < 4; k++) {
    raw[k][0] = 0;
    if (dpSeen[k] && now - dpSeen[k] < 5000) {
      for (uint8_t b = 0; b < dpRawLen[k]; b++) snprintf(raw[k] + b * 3, sizeof(raw[k]) - b * 3, "%02X ", dpRaw[k][b]);
    } else {
      snprintf(raw[k], sizeof(raw[k]), "--");
    }
  }
  Serial.printf("   M22: trans %s | oil pressure %s\n",
                (transMs && now - transMs < 5000) ? (snprintf(tb, sizeof(tb), "%dC (raw %u)", (int)transRaw - 40, transRaw), tb) : "--",
                (oilPMs && now - oilPMs < 2000) ? (snprintf(ob, sizeof(ob), "raw %u", oilPRaw), ob) : "--");
  Serial.printf("   raw: wheel %s| steer %s| brake %s| oil %s\n", raw[0], raw[1], raw[2], raw[3]);
#endif
}

// ---------------- Arduino ----------------
void setup() {
  Serial.begin(115200);

  pinMode(CS_PIN, OUTPUT);
  pinMode(RST_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);

  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);

  digitalWrite(RST_PIN, LOW);
  delay(100);
  digitalWrite(RST_PIN, HIGH);
  delay(100);

  uint8_t s, d;
  spiCycle(0x12, 0x18, s, d);   // init command from the repo examples

  Serial.println("C5 VPW sniffer + poller started");
  canBegin();
}

void loop() {
  pumpRx();      // read whatever the HC58 has

  static bool probed = false;
  if (PROBE_ENABLE && !probed && okCount >= 20) { probed = true; runProbe(); }  // wait until the PCM is answering
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') runProbe();   // PID probe
    if (c == 's') runScan();    // Mode 22 scan of SCAN_TARGET
    if (c == 'd') runDpidProbe();  // Mode $2A probe of EBCM wheel speed / steering / brake pressure and cluster oil temp
    if (c == 'c') printCanStatus();  // CAN controller state and error counters
    if (c == 'm') {             // timestamped marker: type m at each step of a test
      static int markNo = 0;
      Serial.printf("%8lu ---- MARK %d ----\n", (unsigned long)millis(), ++markNo);
    }
  }

  pollTask();    // send the next VPW request when it's time
  canTask();     // send the engine frame to the MXG at 20 Hz
  printStatus(); // decoded values every 250 ms
}
