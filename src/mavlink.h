// ==========================================================================
// CYD GCS - MAVLink telemetry parsing (ArduPilot)
//
// The ELRS backpack forwards MAVLink over UDP broadcast 14550 when its
// Link Mode is set to MAVLink (ArduPilot setups). This module parses the
// common telemetry messages into the shared Telemetry struct.
//
// Supports MAVLink v1 (0xFE) and v2 (0xFD) framing with CRC-16/MCRF4XX and
// the per-message crc_extra byte.
// ==========================================================================
#pragma once
#include <stdint.h>
#include <string.h>
#include "crsf.h"   // Telemetry + rd16/rdu16/rd32/rdu32

#define MAVLINK_MSG_ID_HEARTBEAT           0
#define MAVLINK_MSG_ID_SYS_STATUS          1
#define MAVLINK_MSG_ID_GPS_RAW_INT         24
#define MAVLINK_MSG_ID_ATTITUDE            30
#define MAVLINK_MSG_ID_GLOBAL_POSITION_INT 33
#define MAVLINK_MSG_ID_PARAM_REQUEST_READ  20
#define MAVLINK_MSG_ID_PARAM_REQUEST_LIST  21
#define MAVLINK_MSG_ID_PARAM_VALUE          22
#define MAVLINK_MSG_ID_PARAM_SET            23
#define MAVLINK_MSG_ID_COMMAND_LONG         76
#define MAVLINK_MSG_ID_COMMAND_ACK          77
// messages seen on the wire: validated (crc_extra known) even if not yet used
// by the UI - an unknown crc_extra would make every such frame a silent skip
#define MAVLINK_MSG_ID_MISSION_CURRENT      42
#define MAVLINK_MSG_ID_RC_CHANNELS          65
#define MAVLINK_MSG_ID_VFR_HUD              74
#define MAVLINK_MSG_ID_TIMESYNC             111
#define MAVLINK_MSG_ID_BATTERY_STATUS       147
#define MAVLINK_MSG_ID_HOME_POSITION        242
#define MAVLINK_MSG_ID_STATUSTEXT           253   // FC text messages -> HUD alerts
// used to reject heartbeats from a connected GCS instead of the vehicle
#define MAV_TYPE_GCS                        6
#define MAV_AUTOPILOT_INVALID               8

// CRC-16/MCRF4XX (reflected poly 0x8408, init 0xFFFF) single-byte accumulate
static inline uint16_t mavCrcAcc(uint8_t b, uint16_t crc) {
  uint8_t tmp = b ^ (uint8_t)(crc & 0xFF);
  tmp ^= (uint8_t)(tmp << 4);
  crc = (crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4);
  return crc;
}

static inline float rdF32(const uint8_t *p) { float f; memcpy(&f, p, 4); return f; }

static inline uint8_t mavCrcExtra(uint32_t msgid) {
  switch (msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:           return 50;
    case MAVLINK_MSG_ID_SYS_STATUS:          return 124;
    case MAVLINK_MSG_ID_GPS_RAW_INT:         return 24;
    case MAVLINK_MSG_ID_ATTITUDE:            return 39;
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: return 104;
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:  return 149;
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:  return 159;
    case MAVLINK_MSG_ID_PARAM_VALUE:         return 220;
    case MAVLINK_MSG_ID_PARAM_SET:           return 168;
    case MAVLINK_MSG_ID_COMMAND_LONG:        return 152;
    case MAVLINK_MSG_ID_COMMAND_ACK:         return 143;
    case MAVLINK_MSG_ID_MISSION_CURRENT:     return 28;
    case MAVLINK_MSG_ID_RC_CHANNELS:         return 118;
    case MAVLINK_MSG_ID_VFR_HUD:             return 20;
    case MAVLINK_MSG_ID_TIMESYNC:            return 34;
    case MAVLINK_MSG_ID_BATTERY_STATUS:      return 154;
    case MAVLINK_MSG_ID_HOME_POSITION:       return 104;
    case MAVLINK_MSG_ID_STATUSTEXT:          return 83;
    default: return 0;                       // unknown -> CRC will just not match
  }
}

// ArduPilot Copter main flight modes (custom_mode >> 28)
static inline const char *apModeName(uint32_t custom_mode) {
  switch (custom_mode >> 28) {
    case 0:  return "STABILIZE"; case 1:  return "ACRO";     case 2:  return "ALT_HOLD";
    case 3:  return "AUTO";      case 4:  return "GUIDED";   case 5:  return "LOITER";
    case 6:  return "RTL";       case 7:  return "CIRCLE";   case 9:  return "LAND";
    case 11: return "DRIFT";     case 13: return "SPORT";    case 14: return "FLIP";
    case 15: return "AUTOTUNE";  case 16: return "POSHOLD";  case 17: return "BRAKE";
    case 18: return "THROW";     case 20: return "GUIDED_NG";case 21: return "SMART_RTL";
    case 22: return "FLOWHOLD";  case 23: return "FOLLOW";   case 24: return "ZIGZAG";
    case 26: return "AUTOROTATE";case 27: return "AUTO_RTL";
    default: return "MODE";
  }
}
// vehicle system/component id learned from received HEARTBEATs (uplink target)
static uint8_t mavVehSysId = 1, mavVehCompId = 1;
// parse diagnostics for the status footer: CRC-accepted frames / known
// messages that failed CRC (unknown msgids are ignored, not "bad")
static uint32_t mavOkCt = 0, mavBadCt = 0;

static inline void mavHandle(Telemetry *t, uint32_t msgid, const uint8_t *pl, int n,
                             uint8_t sSys, uint8_t sCmp, uint32_t nowMs) {
  switch (msgid) {
    case MAVLINK_MSG_ID_ATTITUDE:                 // roll/pitch/yaw floats (rad)
      if (n >= 16) {
        t->roll  = rdF32(pl + 4) * 57.2957795f;
        t->pitch = rdF32(pl + 8) * 57.2957795f;
        t->yaw   = rdF32(pl + 12) * 57.2957795f;
        t->haveAtt = true;
      }
      break;
    case MAVLINK_MSG_ID_SYS_STATUS:               // voltage mV, current cA, remaining %
      if (n >= 19) {
        t->battV   = rdu16(pl + 14) / 1000.0f;
        t->battA   = rd16(pl + 16) / 100.0f;
        t->battRem = (uint8_t)pl[18];
        t->haveBat = true;
      }
      break;
    case MAVLINK_MSG_ID_GPS_RAW_INT:              // lat/lon deg*1e7, alt mm, vel cm/s, sats
      // time_usec is u64, so lat@8 lon@12 alt@16 eph@20 epv@22 vel@24
      // cog@26 fix_type@28 satellites_visible@29. MAVLink2 truncates
      // trailing zero bytes, so guard every field group separately.
      if (n >= 20) {
        t->lat    = rd32(pl + 8) / 1e7;
        t->lon    = rd32(pl + 12) / 1e7;
        t->altM   = rd32(pl + 16) / 1000.0f;
        if (n >= 22) {                            // eph: HDOP*100, 0xFFFF = unknown
          uint16_t eph = rdu16(pl + 20);
          t->hdop = (eph == 0xFFFF) ? 0.0f : eph / 100.0f;
        }
        if (n >= 26) t->gsCmS = rdu16(pl + 24);
        if (n >= 29) t->fixType = pl[28];         // 0/1 = no fix, 3 = 3D
        if (n >= 30) t->sats  = pl[29];
        t->haveGps = true;
      }
      break;
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:       // alt AMSL mm, relative_alt mm, hdg cdeg
      if (n >= 28) {
        t->lat    = rd32(pl + 4) / 1e7;
        t->lon    = rd32(pl + 8) / 1e7;
        t->altM   = rd32(pl + 16) / 1000.0f;       // relative_alt (above takeoff)
        t->gpsHdg = rdu16(pl + 26) / 100.0f;
        t->haveGps = true;
      }
      break;
    case MAVLINK_MSG_ID_VFR_HUD:                   // climb rate / heading / throttle
      // airspeed@0 groundspeed@4 alt@8 climb@12 (floats), heading@14 (deg), throttle@16 (%)
      if (n >= 16) {
        t->airSpdMs  = rdF32(pl + 0);
        t->climbMs   = rdF32(pl + 12);
        t->haveClimb = true;
        t->haveVfr   = true;
        uint16_t hdg = rdu16(pl + 14);
        if (hdg <= 360) t->gpsHdg = (float)hdg;
        if (n >= 18) t->thrPct = (float)rdu16(pl + 16);
      }
      break;
    case MAVLINK_MSG_ID_HOME_POSITION:             // home lat/lon -> HUD range + bearing
      if (n >= 12) {
        double hla = rd32(pl + 0) / 1e7, hlo = rd32(pl + 4) / 1e7;
        if (hla != 0.0 || hlo != 0.0) { t->homeLat = hla; t->homeLon = hlo; t->haveHome = true; }
      }
      break;
    case MAVLINK_MSG_ID_BATTERY_STATUS: {          // consumed mAh / amps / remaining %
      // voltages[0]@0 (mV, 0xFFFF = unknown), current_consumed@20 (mAh),
      // current@30 (cA, -1 = unknown), battery_remaining@35 (-1 = unknown)
      if (n >= 32) {
        int32_t used = rd32(pl + 20);
        if (used >= 0 && used < 1000000) t->battMah = (uint32_t)used;
        int16_t cur = rd16(pl + 30);
        if (cur >= 0) t->battA = cur / 100.0f;
        if (n >= 36) {
          int8_t rem = (int8_t)pl[35];
          if (rem >= 0 && rem <= 100) t->battRem = (uint8_t)rem;
        }
      }
      break;
    }
    case MAVLINK_MSG_ID_HEARTBEAT:                 // armed from base_mode, mode from custom_mode
      // a connected GCS broadcasts HEARTBEAT too - it must never set the
      // vehicle mode or steal the uplink target (seen as (255,6) on the wire)
      if (n >= 6 && (sSys == 255 || pl[4] == MAV_TYPE_GCS || pl[5] == MAV_AUTOPILOT_INVALID))
        break;
      if (n >= 7) {
        uint32_t custom_mode = rdu32(pl);
        uint8_t base_mode    = pl[6];
        t->armed = (base_mode & 0x80) != 0;         // MAV_MODE_FLAG_SAFETY_ARMED
        strncpy(t->mode, apModeName(custom_mode), 15);
        t->mode[15] = 0;
        t->haveMode = true;
        mavVehSysId = sSys; mavVehCompId = sCmp;   // uplink target = this vehicle
      }
      break;
    case MAVLINK_MSG_ID_COMMAND_ACK:               // result of a command we sent
      if (n >= 3) {
        t->ackCmd    = rdu16(pl);
        t->ackResult = pl[2];
        t->ackMs     = nowMs;
        if (t->ackCount < 0xFFFF) t->ackCount++;   // any ACK at all proves RX
      }
      break;
    case MAVLINK_MSG_ID_STATUSTEXT:                // FC text -> Mission Planner style alert
      // severity@0, text[50]@1. MAVLink2 truncates trailing zeros, so the text
      // length is n-1 (a full 50-char message may carry id@51 + chunk_seq@53,
      // which tlmPushAlert clamps away).
      if (n >= 2) tlmPushAlert(t, pl[0], pl + 1, n - 1, nowMs);
      break;
    case MAVLINK_MSG_ID_PARAM_VALUE: {             // current parameter value
      // param_value@0 (float), param_count@4, param_index@6, param_id@8 (16 B),
      // param_type@24. MAVLink2 strips trailing zeros, so a value of 0 with a
      // 1-byte type gives a 24-byte payload and a zero value gives 12. Demanding
      // 25 bytes silently dropped those frames, which left their indices
      // permanently unmarked - the walk retried them forever and the table never
      // completed. Accept anything that still carries the id (>= 24) and default
      // the type when the byte was truncated away.
      if (n >= 24) {
        char id[17]; memcpy(id, pl + 8, 16); id[16] = 0;   // param_id @8 (16 B)
        float val   = rdF32(pl);                           // param_value @0
        uint16_t ct = (n >= 6) ? rdu16(pl + 4) : 0;        // param_count @4
        uint16_t ix = (n >= 8) ? rdu16(pl + 6) : 0xFFFF;   // param_index @6
        uint8_t typ = (n >= 25) ? pl[24] : 0;              // param_type @24
        // The FC's count is only a hint. One under-reported (or missing) count
        // used to end the download permanently, so record it verbatim but drive
        // the walk from the highest index actually observed.
        if (ct > 0) paramTotal = ct;
        if (ix != 0xFFFF) {
          if (ix > paramMaxIdx) paramMaxIdx = ix;
          uint16_t need = (uint16_t)(ix + 1);
          if (need > paramWant) paramWant = need;          // grows, never shrinks
          if (!paramHave(ix)) paramNewIdxMs = nowMs;       // progress marker
          paramMark(ix);                                   // index answered
        }
        if (paramTotal > paramWant) paramWant = paramTotal;
        paramLastMs = nowMs;                               // progress marker
        paramReplyCount++;
        // write the standalone param store (not Telemetry - a full param set
        // would bloat every UI snapshot; see crsf.h) and bump the generation
        // counter so the screens can diff cheaply
        int slot = -1;
        for (int i = 0; i < paramStoreCount && slot < 0; i++)
          if (strncmp(paramStore[i].id, id, 16) == 0) slot = i;
        if (slot < 0 && paramStoreCount < TLM_PARAM_MAX) slot = paramStoreCount++;
        if (slot >= 0) {
          memcpy(paramStore[slot].id, id, 17);
          paramStore[slot].value = val;
          paramStore[slot].type  = typ;
          paramStore[slot].valid = 1;
          paramStore[slot].idx   = (ix == 0xFFFF) ? 0xFFFF : ix;
          paramStore[slot].ms    = nowMs;
          paramStoreGen++;
        }
      }
      break;
    }
    default:
      break;
  }
}

// Parse one UDP datagram carrying zero or more MAVLink v1/v2 frames.
static inline void mavlinkParseBuffer(Telemetry *t, const uint8_t *d, int n, uint32_t nowMs) {
  int i = 0;
  while (i < n) {
    uint8_t stx = d[i];
    if (stx != 0xFE && stx != 0xFD) { i++; continue; }
    if (i + ((stx == 0xFE) ? 8 : 12) > n) break;   // full header + CRC must fit
    int  plen  = d[i + 1];
    int  hdr   = (stx == 0xFE) ? 6 : 10;
    uint8_t incompat = (stx == 0xFD) ? d[i + 2] : 0;
    int  frame = hdr + plen + 2 + ((incompat & 0x01) ? 6 : 0);
    if (plen > 200 || i + frame > n) { i++; continue; }

    uint32_t msgid; const uint8_t *pl; uint8_t sSys, sCmp;
    if (stx == 0xFE) { msgid = d[i + 5]; pl = &d[i + 6]; sSys = d[i + 3]; sCmp = d[i + 4]; }
    else {
      msgid = (uint32_t)d[i+7] | ((uint32_t)d[i+8] << 8) | ((uint32_t)d[i+9] << 16);
      pl = &d[i + 10]; sSys = d[i + 5]; sCmp = d[i + 6];
    }

    // CRC-16/MCRF4XX covers everything after the magic byte: len, incompat,
    // compat, seq, sysid, compid, msgid[3] (v1: len, seq, sysid, compid,
    // msgid), then the payload, then crc_extra. Skipping the header bytes was
    // the bug that rejected every frame the backpack delivered.
    uint8_t ce = mavCrcExtra(msgid);
    uint16_t crc = 0xFFFF;
    for (int k = 1; k < hdr; k++) crc = mavCrcAcc(d[i + k], crc);   // len .. msgid
    for (int k = 0; k < plen; k++) crc = mavCrcAcc(pl[k], crc);     // payload
    crc = mavCrcAcc(ce, crc);                                      // crc_extra

    uint16_t rx = (uint16_t)(d[i + hdr + plen] | (d[i + hdr + plen + 1] << 8));
    if (crc == rx) { mavHandle(t, msgid, pl, plen, sSys, sCmp, nowMs); t->anyMs = nowMs; mavOkCt++; }
    else if (ce) mavBadCt++;               // known message, CRC mismatch
    i += frame;
  }
}

// ---- TX framing (MAVLink 2, unsigned) --------------------------------------
// Builds a complete MAVLink2 frame for msgid into out[]. Returns frame length.
static inline int mavBuildFrame(uint8_t *out, uint32_t msgid, const uint8_t *pl, uint8_t plen,
                                uint8_t seq, uint8_t sysid, uint8_t compid) {
  out[0] = 0xFD; out[1] = plen; out[2] = 0; out[3] = 0;   // magic, len, incompat, compat
  out[4] = seq; out[5] = sysid; out[6] = compid;
  out[7] = msgid & 0xFF; out[8] = (msgid >> 8) & 0xFF; out[9] = (msgid >> 16) & 0xFF;
  if (plen) memcpy(out + 10, pl, plen);
  // same coverage as RX: header after the magic, payload, crc_extra
  uint16_t crc = 0xFFFF;
  for (int k = 1; k < 10; k++) crc = mavCrcAcc(out[k], crc);      // len .. msgid
  for (int k = 0; k < plen; k++) crc = mavCrcAcc(pl[k], crc);     // payload
  crc = mavCrcAcc(mavCrcExtra(msgid), crc);                      // crc_extra
  out[10 + plen] = crc & 0xFF; out[11 + plen] = crc >> 8;
  return 12 + plen;
}

