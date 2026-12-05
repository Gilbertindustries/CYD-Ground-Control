// ==========================================================================
// CYD GCS - MSC mode: expose the microSD card to a PC over UART0 (GPIO1/0)
// at 921600 baud. Framed protocol, mirrored by tools/msc_gui.py:
//
//   frame = 0xAA 0x55 | type u8 | len u16le | payload[len] | xor-checksum
//   checksum = type ^ lenL ^ lenH ^ payload[0..len-1]
//
//   host->dev: PING(01) LIST(02 path) GET(03 path) PUT(04 size32+path)
//              DEL(05 path) MKDIR(06 path)
//   dev->host: PONG(81) DATA(82 listing chunk) FILE(83 size32 | raw)
//              READY(84) OK(8F) ERR(8E msg)
//
// The card sits on the CYD's hard-wired VSPI-default wires (clk18/miso19/
// mosi23/cs5) but is driven from the FREE HSPI host re-matrixed onto those
// wires, so the display + touch (VSPI, matrixed to 14/12/13) are untouched.
// ==========================================================================
#pragma once
#include <Arduino.h>
#include <SD.h>

#define MSC_BAUD   921600
#define MSC_SD_CS  5

#define MSC_T_PING   0x01
#define MSC_T_LIST   0x02
#define MSC_T_GET    0x03
#define MSC_T_PUT    0x04
#define MSC_T_DEL    0x05
#define MSC_T_MKDIR  0x06
#define MSC_T_PONG   0x81
#define MSC_T_DATA   0x82
#define MSC_T_FILE   0x83
#define MSC_T_READY  0x84
#define MSC_T_OK     0x8F
#define MSC_T_ERR    0x8E

static SPIClass sdSPI(HSPI);
static bool mscSdOk = false;

// active PUT transfer (survives across frames)
static File mscPutF;
static uint32_t mscPutRem = 0;
static uint32_t mscPutLastMs = 0;

static void mscBegin() {
  sdSPI.begin(18, 19, 23, -1);              // HSPI -> card wires (no VSPI impact)
  mscSdOk = SD.begin(MSC_SD_CS, sdSPI, 10000000, "/sd", 5, false);   // 10 MHz: safer
}
static void mscEnd() {
  if (mscPutF) { mscPutF.close(); mscPutRem = 0; }
  SD.end();
  sdSPI.end();
}

static void mscTx(uint8_t type, const uint8_t *pl, uint16_t n) {
  uint8_t hdr[5] = { 0xAA, 0x55, type, (uint8_t)(n & 0xFF), (uint8_t)(n >> 8) };
  uint8_t cs = type ^ (uint8_t)(n & 0xFF) ^ (uint8_t)(n >> 8);
  for (uint16_t i = 0; i < n; i++) cs ^= pl[i];
  Serial.write(hdr, 5);
  if (n) Serial.write(pl, n);
  Serial.write(&cs, 1);
}
static void mscOk()                    { mscTx(MSC_T_OK, nullptr, 0); }
static void mscReady()                 { mscTx(MSC_T_READY, nullptr, 0); }
static void mscErr(const char *m)      { mscTx(MSC_T_ERR, (const uint8_t *)m, (uint16_t)strlen(m)); }

// copy a frame payload into a NUL-terminated, rooted path; "" = invalid
static void mscPath(const uint8_t *pl, uint16_t n, char *out, uint16_t cap) {
  if (n == 0 || n >= cap || pl[0] != '/' || memchr(pl, 0, n)) { out[0] = 0; return; }
  memcpy(out, pl, n); out[n] = 0;
  if (strstr(out, "..")) out[0] = 0;
}

static void mscList(const char *path) {
  File dir = SD.open(path);
  if (!dir || !dir.isDirectory()) { if (dir) dir.close(); mscErr("no such directory"); return; }
  char buf[470], line[320];
  uint16_t n = 0;
  for (File e = dir.openNextFile(); e; e = dir.openNextFile()) {
    const char *nm = e.name();
    const char *base = strrchr(nm, '/');
    base = (base && base[1]) ? base + 1 : nm;
    if (e.isDirectory()) snprintf(line, sizeof(line), "D\t%s\t0", base);
    else                 snprintf(line, sizeof(line), "F\t%s\t%lu", base, (unsigned long)e.size());
    uint16_t ln = (uint16_t)strlen(line);
    line[ln++] = (char)10;                 // entry terminator (char 10 = LF)
    line[ln] = 0;
    if (n + ln > sizeof(buf)) { mscTx(MSC_T_DATA, (uint8_t *)buf, n); n = 0; delay(1); }
    memcpy(buf + n, line, ln); n = (uint16_t)(n + ln);
    e.close();
  }
  dir.close();
  if (n) mscTx(MSC_T_DATA, (uint8_t *)buf, n);
  mscOk();
}

static void mscGet(const char *path) {
  File f = SD.open(path, FILE_READ);
  if (!f || f.isDirectory()) { if (f) f.close(); mscErr("no such file"); return; }
  uint32_t sz = f.size();
  uint8_t h[4] = { (uint8_t)(sz), (uint8_t)(sz >> 8), (uint8_t)(sz >> 16), (uint8_t)(sz >> 24) };
  mscTx(MSC_T_FILE, h, 4);                 // first FILE frame = size header
  uint8_t b[512];
  int burst = 0;
  while (f.available()) {
    int r = f.read(b, sizeof(b));
    if (r <= 0) break;
    mscTx(MSC_T_FILE, b, (uint16_t)r);
    if ((++burst & 3) == 0) delay(1);      // small pacing: keeps the PC buffer safe
  }
  f.close();
  mscOk();
}

static void mscPutMeta(const uint8_t *pl, uint16_t n) {
  if (n < 5) { mscErr("bad put"); return; }
  uint32_t sz = (uint32_t)pl[0] | ((uint32_t)pl[1] << 8) | ((uint32_t)pl[2] << 16) | ((uint32_t)pl[3] << 24);
  char path[256];
  mscPath(pl + 4, (uint16_t)(n - 4), path, sizeof(path));
  if (!path[0]) { mscErr("bad path"); return; }
  if (mscPutF) mscPutF.close();
  mscPutF = SD.open(path, FILE_WRITE);
  if (!mscPutF) { mscPutRem = 0; mscErr("open failed"); return; }
  mscPutRem = sz;
  mscPutLastMs = millis();
  if (sz == 0) { mscPutF.close(); mscOk(); return; }
  mscReady();
}

static void mscPutData(const uint8_t *pl, uint16_t n) {
  if (!mscPutF || mscPutRem == 0) { mscErr("no put active"); return; }
  uint16_t w = (n < mscPutRem) ? n : (uint16_t)mscPutRem;
  if (mscPutF.write(pl, w) != w) { mscPutF.close(); mscPutRem = 0; mscErr("write failed"); return; }
  mscPutRem -= w;
  mscPutLastMs = millis();
  if (mscPutRem == 0) { mscPutF.close(); mscOk(); }
  else mscReady();
}

static void mscDispatch(uint8_t type, const uint8_t *pl, uint16_t n) {
  char path[256];
  switch (type) {
    case MSC_T_PING: {
      const char *m = mscSdOk ? "mavcyd-msc/1 sd=ok" : "mavcyd-msc/1 sd=none";
      mscTx(MSC_T_PONG, (const uint8_t *)m, (uint16_t)strlen(m));
      break;
    }
    case MSC_T_LIST:
      mscPath(pl, n, path, sizeof(path));
      if (!path[0]) { mscErr("bad path"); break; }
      mscList(path);
      break;
    case MSC_T_GET:
      mscPath(pl, n, path, sizeof(path));
      if (!path[0]) { mscErr("bad path"); break; }
      mscGet(path);
      break;
    case MSC_T_PUT:  mscPutMeta(pl, n); break;
    case MSC_T_FILE: mscPutData(pl, n); break;
    case MSC_T_DEL:
      mscPath(pl, n, path, sizeof(path));
      if (!path[0]) { mscErr("bad path"); break; }
      if (SD.remove(path) || SD.rmdir(path)) mscOk(); else mscErr("delete failed");
      break;
    case MSC_T_MKDIR:
      mscPath(pl, n, path, sizeof(path));
      if (!path[0]) { mscErr("bad path"); break; }
      if (SD.mkdir(path)) mscOk(); else mscErr("mkdir failed");
      break;
    default: mscErr("unknown cmd");
  }
}

// call every loop() pass while SCR_MSC is active
static void mscPoll() {
  // stale PUT: host vanished mid-upload
  if (mscPutF && mscPutRem && (millis() - mscPutLastMs) > 8000) {
    mscPutF.close(); mscPutRem = 0;
  }
  static uint8_t st = 0;              // 0 AA,1 55,2 type,3 lenL,4 lenH,5 body,6 csum
  static uint8_t typ = 0, cs = 0;
  static uint16_t len = 0, got = 0;
  static uint8_t buf[600];
  while (Serial.available() > 0) {
    uint8_t c = (uint8_t)Serial.read();
    switch (st) {
      case 0: if (c == 0xAA) st = 1; break;
      case 1: if (c == 0x55) st = 2; else st = (c == 0xAA) ? 1 : 0; break;
      case 2: typ = c; cs = c; st = 3; break;
      case 3: len = c; cs ^= c; st = 4; break;
      case 4: len |= (uint16_t)c << 8; cs ^= c; got = 0; st = (len > sizeof(buf)) ? 0 : 5; break;
      case 5: buf[got++] = c; cs ^= c; if (got == len) st = 6; break;
      case 6: st = 0; if (c == cs) mscDispatch(typ, buf, len); break;
    }
  }
}