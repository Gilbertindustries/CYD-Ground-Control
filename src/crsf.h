// ==========================================================================
// CYD GCS - CRSF telemetry parsing (pure, no Arduino/TFT dependencies)
//
// The ELRS TX backpack forwards raw CRSF telemetry frames over UDP broadcast
// port 14550 when Backpack -> Telemetry is set to "WiFi". This module turns
// that byte stream into engineering units for the HUD.
//
// Frame layout (TBS CRSF spec):
//   [addr][len][type][payload ...][crc]
//     len  = number of bytes after the len field = payload + 2 (type + crc)
//     crc  = DVB-S2 CRC8 (poly 0xD5, init 0x00) over [type][payload]
// ==========================================================================
#pragma once
#include <stdint.h>
#include <string.h>

// Broadcast telemetry frame types (TBS spec / Betaflight rx-crsf_protocol.h)
#define CRSF_FRAMETYPE_GPS          0x02
#define CRSF_FRAMETYPE_VARIO        0x07
#define CRSF_FRAMETYPE_BATTERY      0x08
#define CRSF_FRAMETYPE_BARO_ALT     0x09
#define CRSF_FRAMETYPE_LINK_STATS   0x14
#define CRSF_FRAMETYPE_ATTITUDE     0x1E
#define CRSF_FRAMETYPE_FLIGHT_MODE  0x21

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Vehicle parameter cache. Kept OUTSIDE the Telemetry struct because every
// tlmSnapshot() is a struct copy onto the UI task's stack - a full ArduPilot
// param set (~700 entries) would overflow it. Written by the core-0 MAVLink
// parser, read by the Parameters screens; guarded by tlmMux.
struct ParamSlot { char id[17]; float value; uint8_t type; uint8_t valid; uint16_t idx; uint32_t ms; };
// ArduPilot vehicles routinely carry >1000 parameters (a boat with defaults is
// ~1000-1200), so the old 1024 cap could truncate the table.
#define TLM_PARAM_MAX 1536
static ParamSlot paramStore[TLM_PARAM_MAX];
static int paramStoreCount = 0;
static volatile uint32_t paramStoreGen = 0;   // bumped on every PARAM_VALUE

// Which parameter INDICES the vehicle has answered for. The fetch is a
// request/response walk over this bitmap (see paramPump in main.cpp): a bulk
// PARAM_REQUEST_LIST stream cannot deliver ~1000 entries over an ELRS link
// (barely ~0.2 params/s), so we ask for one index at a time and track holes.
static uint8_t paramSeen[(TLM_PARAM_MAX + 7) / 8];     // 192 B
// param_count as REPORTED by the FC (raw, whatever it said - including 0 for
// "I don't know"). Kept separate from the size the walk works to, because
// trusting the raw value was a permanent-stall bug: one under-reported count
// ended the download and nothing could ever raise it again.
static volatile uint16_t paramTotal = 0;
// The size the walk actually works to: max(reported count, highest index seen
// + 1). Grows, never shrinks, so the table cannot be cut short by a bad count.
static volatile uint16_t paramWant  = 0;
static volatile uint16_t paramMaxIdx = 0;   // highest param_index ever answered
static volatile uint32_t paramLastMs = 0;   // when a PARAM_VALUE last arrived
static volatile uint32_t paramReplyCount = 0;  // PARAM_VALUE frames accepted
static volatile uint32_t paramNewIdxMs = 0; // when a NEW index was last marked

static inline void paramMark(int idx) {
  if (idx >= 0 && idx < TLM_PARAM_MAX) paramSeen[idx >> 3] |= (uint8_t)(1u << (idx & 7));
}
static inline bool paramHave(int idx) {
  return idx >= 0 && idx < TLM_PARAM_MAX && ((paramSeen[idx >> 3] >> (idx & 7)) & 1u);
}
static inline void paramSeenReset() {
  memset(paramSeen, 0, sizeof(paramSeen));
  paramTotal = 0;
  paramWant  = 0;
  paramMaxIdx = 0;
  paramNewIdxMs = 0;
}

// ---- STATUSTEXT alerts (MAVLink) ------------------------------------------
// Mission Planner style on-screen messages: the flight controller's
// STATUSTEXT frames (arming failures, failsafes, EKF warnings, "PreArm: ...")
// land in this small ring so the HUD can pop them up in big text. The ring
// lives INSIDE Telemetry so tlmSnapshot() hands the UI a consistent copy and
// no locking is needed on the drawing side.
#define TLM_ALERT_MAX   6                // recent messages kept
#define TLM_ALERT_LEN   51               // STATUSTEXT text[50] + NUL
struct TlmAlert {
  char     text[TLM_ALERT_LEN];
  uint8_t  sev;                          // MAV_SEVERITY (0 = emergency)
  uint32_t ms;                           // arrival time (dedupe refreshes this)
  uint32_t seq;                          // monotonic arrival id
};

// MAV_SEVERITY order (lower = worse)
#define TLM_SEV_EMERGENCY 0
#define TLM_SEV_ALERT     1
#define TLM_SEV_CRITICAL  2
#define TLM_SEV_ERROR     3
#define TLM_SEV_WARNING   4
#define TLM_SEV_NOTICE    5
#define TLM_SEV_INFO      6
#define TLM_SEV_DEBUG     7

struct Telemetry {
  // attitude (from 0x1E) - the artificial horizon source
  bool haveAtt;  float pitch, roll, yaw;   // degrees; pitch += nose up
  // battery (from 0x08)
  bool haveBat;  float battV, battA; uint32_t battMah; uint8_t battRem;
  // gps (from 0x02)
  bool haveGps;  double lat, lon; float gsCmS, altM; uint8_t sats; float gpsHdg;
  // gps quality (MAVLink GPS_RAW_INT): hdop 0 = unknown, fixType 0 = none
  float hdop; uint8_t fixType;
  // barometric altitude / vario (0x09 / 0x07)
  bool haveBaro; float baroAltM, varioMs;
  // vertical speed in m/s and the "we have one" flag: CRSF vario, MSP vario or
  // MAVLink VFR_HUD climb rate - the HUD shows one climb value whichever it is
  bool haveClimb; float climbMs;
  // VFR_HUD extras (MAVLink): airspeed m/s, throttle %
  bool haveVfr; float airSpdMs, thrPct;
  // home position (MAVLink HOME_POSITION) -> distance/bearing on the HUD
  bool haveHome; double homeLat, homeLon;
  // link statistics (0x14)
  bool haveLink; int16_t upRssiA, upRssiB, dnRssi; uint8_t upLq, dnLq; int8_t upSnr, dnSnr;
  // flight mode (0x21)
  bool haveMode; char mode[16]; bool armed;
  // freshness
  uint32_t anyMs;   // last time any frame was accepted

  // STATUSTEXT alert ring (newest at alertHead-1); alertSeq counts arrivals
  TlmAlert alert[TLM_ALERT_MAX];
  uint8_t  alertHead, alertCount;
  uint32_t alertSeq;

  // GCS uplink results (MAVLink), written by the core-0 parser (under the
  // telemetry mutex) and read by the Commands / Parameters screens.
  uint32_t ackMs;  uint16_t ackCmd;  uint8_t ackResult;   // last COMMAND_ACK
  // Every COMMAND_ACK ever parsed, regardless of which command it was for.
  // This is what separates "the vehicle never answered" from "it answered
  // something we failed to match" - without it the two look identical.
  uint16_t ackCount;
};

// DVB-S2 CRC8, poly 0xD5, init 0x00
static inline uint8_t crsfCrc8(const uint8_t *p, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
  }
  return crc;
}

static inline int16_t rd16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
static inline uint16_t rdu16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline int32_t rd32(const uint8_t *p) { return (int32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24)); }
static inline uint32_t rdu32(const uint8_t *p) { return (uint32_t)rd32(p); }

static inline bool strcasestr_has(const char *hay, const char *needle) {
  // tiny case-insensitive substring search
  size_t nl = strlen(needle);
  for (const char *h = hay; *h; h++) {
    size_t i = 0;
    while (i < nl && h[i]) {
      char a = h[i], b = needle[i];
      if (a >= 'A' && a <= 'Z') a += 32;
      if (b >= 'A' && b <= 'Z') b += 32;
      if (a != b) break;
      i++;
    }
    if (i == nl) return true;
  }
  return false;
}
static inline void crsfApplyFrame(Telemetry *t, uint8_t type, const uint8_t *pl, int n) {
  switch (type) {
    case CRSF_FRAMETYPE_ATTITUDE:            // int16 pitch,roll,yaw  (rad * 10000)
      if (n >= 6) {
        t->pitch = rd16(pl + 0) / 10000.0f * (180.0f / (float)M_PI);
        t->roll  = rd16(pl + 2) / 10000.0f * (180.0f / (float)M_PI);
        t->yaw   = rd16(pl + 4) / 10000.0f * (180.0f / (float)M_PI);
        t->haveAtt = true;
      }
      break;
    case CRSF_FRAMETYPE_BATTERY:             // u16 volt(0.1V) i16 cur(0.01A) u32 mAh u8 %
      if (n >= 8) {
        t->battV   = rdu16(pl + 0) / 10.0f;
        t->battA   = rd16(pl + 2) / 100.0f;
        t->battMah = rdu32(pl + 4);
        t->battRem = pl[7];
        t->haveBat = true;
      }
      break;
    case CRSF_FRAMETYPE_GPS:                 // i32 lat/lon(1e-7) u16 gs hdg i16 alt u8 sats
      if (n >= 15) {
        t->lat    = rd32(pl + 0) / 1e7;
        t->lon    = rd32(pl + 4) / 1e7;
        t->gsCmS  = rdu16(pl + 8);
        t->gpsHdg = rd16(pl + 10) / 100.0f;
        t->altM   = (rd16(pl + 12) - 10000) / 100.0f;   // cm + 10000 offset
        t->sats   = pl[14];
        t->haveGps = true;
      }
      break;
    case CRSF_FRAMETYPE_BARO_ALT:            // i16 altitude (cm)
      if (n >= 2) { t->baroAltM = rd16(pl) / 100.0f; t->haveBaro = true; }
      break;
    case CRSF_FRAMETYPE_VARIO:               // i16 vertical speed (cm/s)
      if (n >= 2) {
        t->varioMs = rd16(pl) / 100.0f;
        t->climbMs = t->varioMs;             // unified climb value for the HUD
        t->haveClimb = true;
        t->haveBaro = true;
      }
      break;
    case CRSF_FRAMETYPE_LINK_STATS:          // 10 bytes
      if (n >= 8) {
        t->upRssiA = (int16_t)pl[0] - 1;
        t->upRssiB = (int16_t)pl[1] - 1;
        t->upLq    = pl[2];
        t->upSnr   = (int8_t)pl[3];
        t->dnRssi  = (int16_t)pl[5] - 1;
        t->dnLq    = pl[6];
        t->dnSnr   = (int8_t)pl[7];
        t->haveLink = true;
      }
      break;
    case CRSF_FRAMETYPE_FLIGHT_MODE: {       // null-terminated string
      int cpy = n < 15 ? n : 15;
      memcpy(t->mode, pl, cpy);
      t->mode[cpy] = '\0';
      bool dis = strcasestr_has(t->mode, "disarm");
      t->armed = !dis && strcasestr_has(t->mode, "arm");
      t->haveMode = true;
      break;
    }
    default:
      break;
  }
}

// Parse one UDP datagram carrying zero or more complete CRSF frames.
static inline void crsfParseBuffer(Telemetry *t, const uint8_t *d, int n, uint32_t nowMs) {
  int i = 0;
  while (i + 2 < n) {
    uint8_t len = d[i + 1];
    if (len < 2) { i++; continue; }               // not a frame start, resync
    int frame = len + 2;                          // addr + len + (type+payload+crc)
    if (i + frame > n) break;                     // truncated, drop remainder
    uint8_t type = d[i + 2];
    int pn = len - 2;                             // payload byte count
    const uint8_t *pl = &d[i + 3];
    uint8_t crc = crsfCrc8(&d[i + 2], 1 + pn);    // over type+payload
    if (crc == d[i + frame - 1]) {
      crsfApplyFrame(t, type, pl, pn);
      t->anyMs = nowMs;
    }
    i += frame;
  }
}

// ---- STATUSTEXT ring -------------------------------------------------------
// Push one status message into the alert ring. Text is sanitised to printable
// ASCII (the GLCD fonts have no glyphs past 0x7F), trailing blanks are trimmed
// and a rapidly repeated identical message only refreshes its timestamp, so an
// FC that repeats "PreArm: ..." every second can't spam the banner.
static inline void tlmPushAlert(Telemetry *t, uint8_t sev, const uint8_t *txt, int n,
                                uint32_t nowMs) {
  if (!t || !txt || n <= 0) return;
  char buf[TLM_ALERT_LEN];
  int o = 0;
  for (int i = 0; i < n && o < TLM_ALERT_LEN - 1; i++) {
    uint8_t c = txt[i];
    if (c == 0) break;                            // MAVLink2 truncation / NUL
    if (c == '\r' || c == '\n' || c == '\t') { buf[o++] = ' '; continue; }
    buf[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
  }
  while (o > 0 && buf[o - 1] == ' ') o--;          // trim trailing blanks
  if (o == 0) return;
  buf[o] = 0;
  if (t->alertCount) {                            // dedupe recent repetition
    uint8_t last = (uint8_t)((t->alertHead + TLM_ALERT_MAX - 1) % TLM_ALERT_MAX);
    if (strncmp(t->alert[last].text, buf, TLM_ALERT_LEN) == 0 &&
        (uint32_t)(nowMs - t->alert[last].ms) < 5000u) {
      t->alert[last].ms  = nowMs;
      t->alert[last].sev = sev;
      t->alertSeq++;                              // still a fresh arrival
      return;
    }
  }
  TlmAlert &a = t->alert[t->alertHead];
  memcpy(a.text, buf, (size_t)o + 1);
  a.sev = sev;
  a.ms  = nowMs;
  a.seq = ++t->alertSeq;
  t->alertHead = (uint8_t)((t->alertHead + 1) % TLM_ALERT_MAX);
  if (t->alertCount < TLM_ALERT_MAX) t->alertCount++;
}

