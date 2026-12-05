// ==========================================================================
// CYD GCS - MSP (MultiWii Serial Protocol) telemetry parsing (iNav / Betaflight)
//
// For flight controllers that expose telemetry as MSP. Frame:
//   '$' 'M' [dir '>'|'<'] [cmd u8] [len u8] [payload...] [cksum u8]
//   checksum = XOR of cmd, len and payload bytes.
// Populates the same shared Telemetry struct as the CRSF/MAVLink parsers.
// ==========================================================================
#pragma once
#include <stdint.h>
#include <string.h>
#include "crsf.h"   // Telemetry + rd16/rdu16/rd32/rdu32

#define MSP_CMD_ALTITUDE      10    // EstAlt(cm) + vario(cm/s)
#define MSP_CMD_STATUS        101   // ... flags (armed = bit0)
#define MSP_CMD_RAW_GPS       106   // fix, sats, lat, lon, alt, speed
#define MSP_CMD_ATTITUDE      108   // roll, pitch, yaw (deg * 10)
#define MSP_CMD_ANALOG        110   // vbat(0.1V), rssi, amperage(0.01A)

static inline void mspHandle(Telemetry *t, uint8_t cmd, const uint8_t *pl, int n) {
  switch (cmd) {
    case MSP_CMD_ATTITUDE:                    // deg * 10
      if (n >= 6) {
        t->roll  = rd16(pl + 0) / 10.0f;
        t->pitch = rd16(pl + 2) / 10.0f;
        t->yaw   = rd16(pl + 4) / 10.0f;
        t->haveAtt = true;
      }
      break;
    case MSP_CMD_RAW_GPS:
      if (n >= 14) {
        t->sats   = pl[1];
        t->lat    = rd32(pl + 2) / 1e7;
        t->lon    = rd32(pl + 6) / 1e7;
        t->altM   = rdu16(pl + 10);          // meters
        t->gsCmS  = rdu16(pl + 12);          // cm/s
        t->haveGps = true;
      }
      break;
    case MSP_CMD_ANALOG:                      // vbat 0.1V, amperage 0.01A
      if (n >= 5) {
        t->battV = pl[0] / 10.0f;
        t->battA = rd16(pl + 3) / 100.0f;
        t->haveBat = true;
      }
      break;
    case MSP_CMD_ALTITUDE:                    // EstAlt cm, vario cm/s
      if (n >= 4) {
        t->baroAltM = rd32(pl) / 100.0f;
        if (n >= 6) {
          t->varioMs = rd16(pl + 4) / 100.0f;
          t->climbMs = t->varioMs;
          t->haveClimb = true;
        }
        t->haveBaro = true;
      }
      break;
    case MSP_CMD_STATUS:                      // flags u32 at offset 6, armed = bit0
      if (n >= 12) {
        t->armed = (rdu32(pl + 6) & 0x01) != 0;
        strncpy(t->mode, t->armed ? "ARM" : "SAFE", 15);
        t->mode[15] = 0;
        t->haveMode = true;
      }
      break;
    default:
      break;
  }
}

// Parse one UDP datagram carrying zero or more MSP frames.
static inline void mspParseBuffer(Telemetry *t, const uint8_t *d, int n, uint32_t nowMs) {
  int i = 0;
  while (i < n) {
    if (d[i] != '$') { i++; continue; }
    if (i + 6 > n) break;
    if (d[i + 1] != 'M') { i++; continue; }
    uint8_t cmd = d[i + 3];
    int len = d[i + 4];
    if (i + 6 + len > n) { i++; continue; }          // truncated
    const uint8_t *pl = &d[i + 5];
    uint8_t sum = 0;
    for (int k = 0; k <= len + 1; k++) sum ^= d[i + 3 + k];   // cmd, len, payload
    if (sum == d[i + 5 + len]) { mspHandle(t, cmd, pl, len); t->anyMs = nowMs; }
    i += 6 + len;
  }
}
