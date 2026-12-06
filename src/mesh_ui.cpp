// ==========================================================================
// CYD GCS - Meshtastic tab implementation  (see mesh_ui.h for the contract)
// ==========================================================================
#include <Arduino.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "mesh_ui.h"
#include "cyd_ui.h"      // tft, gDark, palette, Screen, ui* services

// ---------------- tunables --------------------------------------------------
#define MSH_MAX      32                    // node slots
#define MSH_ROW_H    14                    // node-row pitch (font 1)
#define MSH_ROWS      9                    // visible node rows
#define MSH_LINES    16                    // dirty-gated line slots
#define MSH_LINE_MAX 68

#define MLOG_LINES   14                    // boot-console rows
#define MLOG_LEN     56

#define MSG_MAX      24                    // message ring
#define MSG_LEN      56

#define MSH_GREEN    0x2F4D                // brand green, RGB565
#define MSH_LOGO_MS  1800

// detail screen action rows
#define DET_ROWS 4
static const char *DET_LABEL[DET_ROWS] = { "Send message", "Messages", "Refresh radio", "Back" };

// ---------------- state -----------------------------------------------------
// --- node DB (fed by the S3's `msh:` lines) ---
static char     mshStage[14] = "off";
static char     mshNode[12]  = "";          // our node number, hex
static char     mshFw[24]    = "";          // radio firmware
static int      mshCount     = 0;           // nodedb count the S3 reported
static uint32_t mshId[MSH_MAX];
static char     mshName[MSH_MAX][7];        // short_name  (what the radio calls it)
static char     mshLong[MSH_MAX][25];       // long_name   (the readable one)
static uint8_t  mshBat[MSH_MAX];            // battery %, 0 = not reported
static float    mshVolt[MSH_MAX];           // volts,     0 = not reported
static float    mshTemp[MSH_MAX], mshHum[MSH_MAX], mshPres[MSH_MAX];  // env sensors
static bool     mshEnv[MSH_MAX];            // has this node ever sent EnvironmentMetrics?
static float    mshSnr[MSH_MAX];
static uint8_t  mshHop[MSH_MAX], mshFav[MSH_MAX], mshUnread[MSH_MAX];
static int      mshNodes = 0, mshScroll = 0, mshSel = 0;
// Meshtastic Bluetooth, toggled from the node list.  The IO board turns the
// modem's Bluetooth OFF by itself as soon as the radio comes up, so this starts
// false to match; toggling sends `mshbt on|off` over the link.
static bool     mshBtOn  = false;
static uint32_t mshMs = 0;                  // when the last msh: line arrived

// --- messages (in/out ring; filtered per peer for the thread view) ---
static uint32_t msgPeer[MSG_MAX];
static uint8_t  msgDir[MSG_MAX];            // 0 = in, 1 = out
static char     msgText[MSG_MAX][MSG_LEN];
static int      msgCount = 0, msgHead = 0;
static int      msgScroll = 0;
static uint32_t curPeer = 0;                // node num whose thread is open
static int      detSel  = 0;                // detail action row

// --- boot console ---
static char     mlog[MLOG_LINES][MLOG_LEN];
static int      mlogHead = 0, mlogCount = 0;
static uint32_t mlogGen  = 0;
static bool     mshStarted = false;         // has the user said "yes"?
static uint32_t mshLogoMs = 0;
static uint32_t mshLogMs  = 0;
static uint32_t mshTickMs = 0;

// --- dirty-gated line cache (shared by every mesh screen) ---
static char     mshCache[MSH_LINES][MSH_LINE_MAX];
static uint16_t mshCacheCol[MSH_LINES];
static uint16_t mshCacheBg[MSH_LINES];

// ---------------- helpers ---------------------------------------------------
// One dirty-gated line: repaints its strip only when the text, the foreground
// OR the background changed, so a static screen (or a repeated `msh:` burst)
// pushes zero pixels - the same rule the rest of the UI follows.
static void mshRowBg(int slot, int x, int y, int font, const char *txt, uint16_t col, uint16_t bg) {
  if (slot < 0 || slot >= MSH_LINES) return;
  if (strcmp(mshCache[slot], txt) == 0 && mshCacheCol[slot] == col && mshCacheBg[slot] == bg) return;
  strncpy(mshCache[slot], txt, MSH_LINE_MAX - 1);
  mshCache[slot][MSH_LINE_MAX - 1] = 0;
  mshCacheCol[slot] = col;
  mshCacheBg[slot]  = bg;
  tft.fillRect(0, y, SCREEN_W, (font == 2) ? 18 : 12, bg);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(col, bg);
  if (*txt) tft.drawString(txt, x, y, font);
}
static void mshRow(int slot, int x, int y, int font, const char *txt, uint16_t col) {
  mshRowBg(slot, x, y, font, txt, col, TFT_BLACK);
}

static void mshClearCache() {
  memset(mshCache, 0, sizeof(mshCache));
  memset(mshCacheCol, 0, sizeof(mshCacheCol));
  memset(mshCacheBg, 0, sizeof(mshCacheBg));
}

// the S3's console, colour-coded so a glance finds the interesting line
static uint16_t mlogColor(const char *s) {
  if (!strncmp(s, "!!", 2))                                   return COL_BAD;
  if (strstr(s, "CRASH")   || strstr(s, "COLLAPSE") ||
      strstr(s, "no answer") || strstr(s, "EMPTY") ||
      strstr(s, "failed")  || strstr(s, "error"))             return COL_BAD;
  if (!strncmp(s, "===", 3))                                  return COL_ACC;
  if (strstr(s, "SUCCESS") || strstr(s, "ready"))             return COL_GOOD;
  if (!strncmp(s, "proto<", 6))                               return COL_SOFT;
  if (!strncmp(s, "proto:", 6))                               return TFT_CYAN;
  if (!strncmp(s, "mesh:", 5))                                return COL_ACC;
  if (!strncmp(s, "C3<", 3) || !strncmp(s, "C3>", 3) ||
      !strncmp(s, "C3 ", 3))                                  return COL_MUTED;
  return TFT_SILVER;
}

static void mlogPush(const char *s) {
  strncpy(mlog[mlogHead], s, MLOG_LEN - 1);
  mlog[mlogHead][MLOG_LEN - 1] = 0;
  mlogHead = (mlogHead + 1) % MLOG_LINES;
  if (mlogCount < MLOG_LINES) mlogCount++;
  mlogGen++;
}

// index of the i-th oldest entry in a ring
static int ringIdx(int i, int count, int head, int cap) {
  int first = (count < cap) ? 0 : head;
  return (first + i) % cap;
}

// how many messages involve curPeer
static int msgFiltered() {
  int n = 0;
  for (int i = 0; i < msgCount; i++)
    if (msgPeer[ringIdx(i, msgCount, msgHead, MSG_MAX)] == curPeer) n++;
  return n;
}

// find (or create) the node-DB row for a node number
static int nodeIndex(uint32_t num) {
  for (int i = 0; i < mshNodes; i++) if (mshId[i] == num) return i;
  return -1;
}

static const char *stageText(uint16_t *col) {
  if      (!strcmp(mshStage, "ready"))    { *col = COL_GOOD;  return "ready"; }
  else if (!strcmp(mshStage, "fail"))     { *col = COL_BAD;   return "no answer - check the link"; }
  else if (!strcmp(mshStage, "off"))      { *col = COL_MUTED; return "radio is held in reset"; }
  else if (!strcmp(mshStage, "config"))   { *col = COL_ACC;   return "reading config ..."; }
  else if (!strcmp(mshStage, "link"))     { *col = COL_ACC;   return "opening the proto link ..."; }
  else if (!strcmp(mshStage, "launcher")) { *col = COL_ACC;   return "launcher [SELECT APP]"; }
  else if (!strcmp(mshStage, "mesh"))     { *col = COL_ACC;   return "booting meshtastic ..."; }
  *col = COL_ACC; return "starting ...";
}

// ==========================================================================
// node list
// ==========================================================================
static void drawList(bool force) {
  if (force) mshClearCache();
  char b[MSH_LINE_MAX];

  mshRow(0, 4, HEADER_H + 2, 2, "Meshtastic", COL_ACC);

  // Entry state: nothing is read from the radio until the user says yes, so a
  // deliberate start is always explicit (never a pointless read of a chip that
  // is still held in reset).
  if (!mshStarted) {
    const char *st = "state unknown yet";
    uint16_t    sc = COL_MUTED;
    if      (!strcmp(mshStage, "ready")) { st = "already up";        sc = COL_GOOD; }
    else if (!strcmp(mshStage, "off"))   { st = "radio held in reset"; sc = COL_MUTED; }
    mshRow(1, 4, HEADER_H + 34, 2, "Start Meshtastic?", TFT_WHITE);
    snprintf(b, sizeof(b), "%s", st);
    mshRow(2, 4, HEADER_H + 58, 1, b, sc);
    mshRow(3, 4, SCREEN_H - 10, 1, "click:yes     hold:no", COL_MUTED);
    for (int i = 4; i < MSH_LINES; i++) mshRowBg(i, 4, 100 + (i - 4) * MSH_ROW_H, 1, "", TFT_SILVER, TFT_BLACK);
    return;
  }

  // stage, colour-coded so "what is it doing" reads at a glance
  uint16_t sc;
  const char *st = stageText(&sc);
  snprintf(b, sizeof(b), "%s", st);
  mshRow(1, 4, HEADER_H + 20, 2, b, sc);

  // the app's "NODES" strip, plus who *we* are and any unread count
  int unread = 0;
  for (int i = 0; i < mshNodes; i++) unread += mshUnread[i];
  if (unread) snprintf(b, sizeof(b), "NODES %d   %s   fw %s   +%d",
                       mshCount, mshNode[0] ? mshNode : "-", mshFw[0] ? mshFw : "-", unread);
  else        snprintf(b, sizeof(b), "NODES %d   %s   fw %s",
                       mshCount, mshNode[0] ? mshNode : "-", mshFw[0] ? mshFw : "-");
  mshRow(2, 4, HEADER_H + 40, 2, b, TFT_SILVER);

  // keep the selection inside the visible window.  The list has TWO extra entries
  // after the nodes - "Shut down radio" and "Meshtastic BT" - so the selectable
  // range is 0..mshNodes+1.
  const int total = mshNodes + 2;
  if (mshSel < 0) mshSel = 0;
  if (mshSel >= total) mshSel = total - 1;
  if (mshSel < mshScroll) mshScroll = mshSel;
  if (mshSel >= mshScroll + MSH_ROWS) mshScroll = mshSel - MSH_ROWS + 1;
  if (mshScroll < 0) mshScroll = 0;

  const int      top = HEADER_H + 60;
  const uint32_t me  = (uint32_t)strtoul(mshNode, NULL, 16);
  for (int i = 0; i < MSH_ROWS; i++) {
    const int idx = mshScroll + i;
    char un[8] = "";
    bool mine = false, sel = (idx == mshSel);
    uint16_t fg = sel ? TFT_WHITE : TFT_SILVER;
    if (idx < mshNodes) {
      mine = (mshId[idx] == me);
      if (mshUnread[idx]) snprintf(un, sizeof(un), " +%u", (unsigned)mshUnread[idx]);
      // NAMES, not ids.  The hex node number is identity, and identity belongs on
      // the detail screen - a list is for reading who is out there.
      snprintf(b, sizeof(b), "%c%-17.17s %-5.5s %5.1f %uh%s%s",
               sel ? '>' : ' ',
               mshLong[idx][0] ? mshLong[idx] : mshName[idx], mshName[idx],
               mshSnr[idx], (unsigned)mshHop[idx], mshFav[idx] ? " *" : "", un);
      fg = sel ? TFT_WHITE : (mine ? COL_ACC : TFT_SILVER);
    } else if (idx == mshNodes) {
      snprintf(b, sizeof(b), "  -- Shut down radio --");       // action row 1
      fg = sel ? TFT_WHITE : COL_BAD;
    } else if (idx == mshNodes + 1) {
      snprintf(b, sizeof(b), "  -- Meshtastic BT: %s --", mshBtOn ? "on" : "off");
      fg = sel ? TFT_WHITE : COL_ACC;                          // action row 2
    } else {
      b[0] = 0;
    }
    mshRowBg(3 + i, 4, top + i * MSH_ROW_H, 1, b, fg, sel ? COL_LINE : TFT_BLACK);
  }

  if (mshNodes > 0)
    snprintf(b, sizeof(b), "rot:select click:open hold:menu   %d/%d", mshSel + 1, total);
  else
    snprintf(b, sizeof(b), "no nodes - hold:menu");
  mshRowBg(3 + MSH_ROWS, 4, SCREEN_H - 10, 1, b, COL_MUTED, TFT_BLACK);
}

// ==========================================================================
// boot console (the S3's console, mirrored while the radio starts)
// ==========================================================================
static void drawLog(bool force) {
  if (force) mshClearCache();
  char b[MLOG_LEN];

  mshRow(0, 4, HEADER_H + 2, 2, "Meshtastic boot", COL_ACC);

  uint16_t sc;
  const char *st = stageText(&sc);
  snprintf(b, sizeof(b), "%s", st);
  mshRow(1, 4, HEADER_H + 20, 1, b, sc);

  const int top = HEADER_H + 32;
  for (int i = 0; i < MLOG_LINES; i++) {
    if (i < mlogCount) snprintf(b, sizeof(b), "%s", mlog[ringIdx(i, mlogCount, mlogHead, MLOG_LINES)]);
    else               b[0] = 0;
    mshRow(2 + i, 2, top + i * 12, 1, b, *b ? mlogColor(b) : TFT_SILVER);
  }
}

// ==========================================================================
// splash (plays once the MODEM has finished booting)
// ==========================================================================
static void drawLogo() {
  tft.fillScreen(TFT_BLACK);
  uiDrawStatus(true);

  const int bx = SCREEN_W / 2 - 44;
  const int by = 46;
  const int bs = 88;
  tft.fillRoundRect(bx, by, bs, bs, 16, MSH_GREEN);
  tft.fillTriangle(bx + 12, by + 62, bx + 32, by + 26, bx + 52, by + 62, TFT_WHITE);
  tft.fillTriangle(bx + 38, by + 62, bx + 58, by + 26, bx + 78, by + 62, TFT_WHITE);

  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("Meshtastic", SCREEN_W / 2, by + bs + 8, 4);

  char b[48];
  if (mshNode[0]) snprintf(b, sizeof(b), "%s    %d nodes", mshNode, mshCount);
  else            snprintf(b, sizeof(b), "radio ready");
  tft.setTextColor(MSH_GREEN, TFT_BLACK);
  tft.drawString(b, SCREEN_W / 2, by + bs + 44, 2);
  tft.setTextDatum(TL_DATUM);
}

// ==========================================================================
// node detail (info + actions)
// ==========================================================================
static void drawDetail(bool force) {
  if (force) mshClearCache();
  char b[MSH_LINE_MAX];

  const int ni = nodeIndex(curPeer);
  snprintf(b, sizeof(b), "%s", ni >= 0 ? (mshLong[ni][0] ? mshLong[ni] : mshName[ni]) : "node");
  mshRow(0, 4, HEADER_H + 2, 2, b, COL_ACC);

  // The ID lives HERE, and only here - this is the screen you came to for identity.
  // Shown the way Meshtastic writes it, !a1b2c3d4, not a truncated 16-bit stub.
  if (ni >= 0) snprintf(b, sizeof(b), "!%08X %s %.1f %s",
                        (unsigned)mshId[ni], mshName[ni], mshSnr[ni],
                        mshFav[ni] ? "favourite" : "peer");
  else         snprintf(b, sizeof(b), "no longer in the node DB");
  mshRow(1, 4, HEADER_H + 22, 1, b, TFT_SILVER);

  // How far away it is, and anything the node reports about itself.  Both halves
  // are optional: a node whose DeviceMetrics we never saw just shows the hops, and
  // "direct" is 0 hops (heard by our own radio, no relaying).
  if (ni >= 0) {
    char hop[20];
    if (mshHop[ni] == 0) snprintf(hop, sizeof(hop), "direct");
    else                 snprintf(hop, sizeof(hop), "%u hops away", (unsigned)mshHop[ni]);
    if      (mshBat[ni] && mshVolt[ni] > 0.0f)
      snprintf(b, sizeof(b), "%s   batt %u%%  %.2fV", hop, (unsigned)mshBat[ni], mshVolt[ni]);
    else if (mshBat[ni])
      snprintf(b, sizeof(b), "%s   batt %u%%", hop, (unsigned)mshBat[ni]);
    else if (mshVolt[ni] > 0.0f)
      snprintf(b, sizeof(b), "%s   %.2fV", hop, mshVolt[ni]);
    else
      snprintf(b, sizeof(b), "%s", hop);
    mshRow(2, 4, HEADER_H + 36, 1, b, TFT_SILVER);
  }

  // Sensor telemetry, if this node has ever broadcast EnvironmentMetrics.  Row id
  // 9: 0..2 are the header lines and 3+ are the action rows, so it must not
  // collide with either.
  if (ni >= 0 && mshEnv[ni]) {
    snprintf(b, sizeof(b), "%.1fC  %.0f%%rh  %.0fhPa", mshTemp[ni], mshHum[ni], mshPres[ni]);
    mshRow(9, 4, HEADER_H + 50, 1, b, COL_GOOD);
  }

  const int top = HEADER_H + 66;
  for (int i = 0; i < DET_ROWS; i++) {
    char lb[48];
    if (i == 1 && mshUnread[ni >= 0 ? ni : 0]) snprintf(lb, sizeof(lb), "%s (+%u)", DET_LABEL[i], (unsigned)mshUnread[ni >= 0 ? ni : 0]);
    else                                       snprintf(lb, sizeof(lb), "%s", DET_LABEL[i]);
    bool sel = (i == detSel);
    mshRowBg(3 + i, 6, top + i * ROW_H, 2, lb, sel ? TFT_WHITE : TFT_SILVER, sel ? COL_LINE : TFT_BLACK);
  }
  mshRowBg(3 + DET_ROWS, 4, SCREEN_H - 10, 1, "rot:move click:go hold:back", COL_MUTED, TFT_BLACK);
}

// ==========================================================================
// message thread (the messages involving curPeer)
// ==========================================================================
static void drawThread(bool force) {
  if (force) mshClearCache();
  char b[MSH_LINE_MAX];

  const int ni = nodeIndex(curPeer);
  snprintf(b, sizeof(b), "%s", ni >= 0 ? (mshLong[ni][0] ? mshLong[ni] : mshName[ni]) : "node");
  mshRow(0, 4, HEADER_H + 2, 2, b, COL_ACC);

  const int rows = 10;
  const int tot  = msgFiltered();
  if (msgScroll > tot - rows) msgScroll = tot - rows;
  if (msgScroll < 0) msgScroll = 0;

  int seen = 0, slot = 0;
  for (int i = 0; i < msgCount && slot < rows; i++) {
    int k = ringIdx(i, msgCount, msgHead, MSG_MAX);
    if (msgPeer[k] != curPeer) continue;
    if (seen++ < msgScroll) continue;
    uint8_t dir = msgDir[k];
    snprintf(b, sizeof(b), "%c %.50s", dir ? '>' : '<', msgText[k]);
    mshRow(2 + slot, 4, HEADER_H + 26 + slot * 14, 1, b, dir ? COL_GOOD : TFT_SILVER);
    slot++;
  }
  if (tot == 0) mshRow(2, 4, HEADER_H + 40, 1, "no messages - click to compose", COL_MUTED);
  for (int i = slot; i < rows; i++) mshRow(2 + i, 4, HEADER_H + 26 + i * 14, 1, "", TFT_SILVER);
  snprintf(b, sizeof(b), "click:compose hold:back   %d/%d", msgScroll + 1, tot ? tot : 1);
  mshRowBg(2 + rows, 4, SCREEN_H - 10, 1, b, COL_MUTED, TFT_BLACK);
}

// ==========================================================================
// message store + send
// ==========================================================================
static void addMsg(uint32_t peer, uint8_t dir, const char *text) {
  strncpy(msgText[msgHead], text, MSG_LEN - 1);
  msgText[msgHead][MSG_LEN - 1] = 0;
  msgPeer[msgHead] = peer;
  msgDir[msgHead]  = dir;
  msgHead = (msgHead + 1) % MSG_MAX;
  if (msgCount < MSG_MAX) msgCount++;
  if (!dir) {                                    // inbound -> unread for that peer
    int ni = nodeIndex(peer);
    if (ni >= 0) mshUnread[ni]++;
  }
}

static void markRead(uint32_t peer) {
  int ni = nodeIndex(peer);
  if (ni >= 0) mshUnread[ni] = 0;
}

static void sendMeshText(const char *text) {
  char b[MSG_LEN + 24];
  snprintf(b, sizeof(b), "msgsend:%08x,%s", (unsigned)curPeer, text);
  uiSendLink(b);
}

// ==========================================================================
// link input
// ==========================================================================
// "msh:" payload: boot,<stage> | info,<node>,<fw>,<cnt> | node,... | end,<cnt>
void meshUiOnMsh(const char *v) {
  mshMs = millis();

  if (!strncmp(v, "boot,", 5)) {
    strncpy(mshStage, v + 5, sizeof(mshStage) - 1);
    mshStage[sizeof(mshStage) - 1] = 0;
    if      (uiCurrentScreen() == SCR_MESH)    drawList(false);
    else if (uiCurrentScreen() == SCR_MESHLOG) {
      drawLog(false);
      if (!strcmp(mshStage, "ready")) {          // modem booted: stop, splash, then the UI
        uiSendLink("ct62 mon off");
        mshStarted = true;
        mshLogoMs  = millis();
        uiGoScreen(SCR_MESHLOGO);
      }
    }
    return;
  }

  if (!strncmp(v, "info,", 5)) {
    char t[72]; strncpy(t, v + 5, sizeof(t) - 1); t[sizeof(t) - 1] = 0;
    char *c1 = strchr(t, ',');
    if (!c1) return;
    *c1 = 0;
    char *c2 = strchr(c1 + 1, ',');
    if (!c2) return;
    *c2 = 0;
    strncpy(mshNode, t, sizeof(mshNode) - 1);  mshNode[sizeof(mshNode) - 1] = 0;
    strncpy(mshFw, c1 + 1, sizeof(mshFw) - 1); mshFw[sizeof(mshFw) - 1] = 0;
    mshCount = atoi(c2 + 1);
    mshNodes = 0; mshScroll = 0; mshSel = 0;   // a fresh info starts a fresh DB
    if (uiCurrentScreen() == SCR_MESH) drawList(false);
    return;
  }

  // msh:env,<num>,<temp C>,<hum %>,<hPa> - EnvironmentMetrics from a TELEMETRY_APP
  // packet.  These never appear in the node DB, so they arrive whenever the node
  // decides to broadcast, which is why they are kept separately and not cleared
  // when the list is re-read.
  if (!strncmp(v, "env,", 4)) {
    char t[64]; strncpy(t, v + 4, sizeof(t) - 1); t[sizeof(t) - 1] = 0;
    char *f[4] = {0}; int nf = 0; char *q = t;
    while (nf < 4 && q) {
      f[nf++] = q;
      char *c = strchr(q, ',');
      if (c) { *c = 0; q = c + 1; } else q = NULL;
    }
    if (nf >= 3) {
      const uint32_t num = (uint32_t)strtoul(f[0], NULL, 16);
      for (int i = 0; i < mshNodes; i++) {
        if (mshId[i] != num) continue;
        mshTemp[i] = (float)atof(f[1]);
        mshHum[i]  = (float)atof(f[2]);
        mshPres[i] = (nf >= 4 && f[3]) ? (float)atof(f[3]) : 0.0f;
        mshEnv[i]  = true;
        break;
      }
      if (uiCurrentScreen() == SCR_MESHDETAIL) drawDetail(false);
    }
    return;
  }

  // msh:tele,<num>,<bat %>,<volts> - a DeviceMetrics telemetry packet.  Same data
  // the node DB carries, but this is the LIVE one (the radio broadcasts it).
  if (!strncmp(v, "tele,", 5)) {
    char t[48]; strncpy(t, v + 5, sizeof(t) - 1); t[sizeof(t) - 1] = 0;
    char *f[3] = {0}; int nf = 0; char *q = t;
    while (nf < 3 && q) {
      f[nf++] = q;
      char *c = strchr(q, ',');
      if (c) { *c = 0; q = c + 1; } else q = NULL;
    }
    if (nf >= 2) {
      const uint32_t num = (uint32_t)strtoul(f[0], NULL, 16);
      for (int i = 0; i < mshNodes; i++) {
        if (mshId[i] != num) continue;
        const uint8_t bt = (uint8_t)atoi(f[1]);
        const float   vl = (nf >= 3 && f[2]) ? (float)atof(f[2]) : 0.0f;
        if (bt)       mshBat[i]  = bt;
        if (vl > 0.0f) mshVolt[i] = vl;
        break;
      }
      if (uiCurrentScreen() == SCR_MESHDETAIL) drawDetail(false);
    }
    return;
  }

  if (!strncmp(v, "node,", 5)) {
    if (mshNodes >= MSH_MAX) return;
    char t[96]; strncpy(t, v + 5, sizeof(t) - 1); t[sizeof(t) - 1] = 0;
    char *f[8] = {0}; int nf = 0; char *q = t;
    while (nf < 8 && q) {
      f[nf++] = q;
      char *c = strchr(q, ',');
      if (c) { *c = 0; q = c + 1; } else q = NULL;
    }
    if (nf < 5) return;
    mshId[mshNodes]   = (uint32_t)strtoul(f[0], NULL, 16);
    strncpy(mshName[mshNodes], f[1], 6); mshName[mshNodes][6] = 0;
    mshSnr[mshNodes]  = atof(f[2]);
    mshHop[mshNodes]  = (uint8_t)atoi(f[3]);
    mshFav[mshNodes]  = (uint8_t)atoi(f[4]);
    // f[5] = long_name, f[6] = battery %, f[7] = volts.  All optional on purpose:
    // an S3 that predates a field simply stops early and we fall back to showing
    // less, rather than showing something wrong.
    if (nf >= 6 && f[5]) { strncpy(mshLong[mshNodes], f[5], 24); mshLong[mshNodes][24] = 0; }
    else                   mshLong[mshNodes][0] = 0;
    mshBat[mshNodes]  = (nf >= 7 && f[6]) ? (uint8_t)atoi(f[6]) : 0;
    mshVolt[mshNodes] = (nf >= 8 && f[7]) ? (float)atof(f[7])   : 0.0f;
    mshUnread[mshNodes] = 0;
    mshNodes++;
    if (uiCurrentScreen() == SCR_MESH) drawList(false);
    return;
  }

  if (!strncmp(v, "end,", 4)) {
    mshCount = atoi(v + 4);
    if (uiCurrentScreen() == SCR_MESH) drawList(false);
    return;
  }
}

// "log:" payload: the S3's console, mirrored during the radio bring-up
void meshUiOnLog(const char *v) { mlogPush(v); }

// "msg:" payload: "<hex-from>,<text>"  ->  an inbound text message
void meshUiOnMsg(const char *v) {
  uint32_t from = (uint32_t)strtoul(v, NULL, 16);
  const char *c = strchr(v, ',');
  if (!c) return;
  addMsg(from, 0, c + 1);
  Screen s = uiCurrentScreen();
  if (s == SCR_MESH)       drawList(false);
  else if (s == SCR_MESHTHREAD && from == curPeer) { markRead(from); drawThread(false); }
}

// "msgsent:" payload: "<hex-to>,<ok|err>"  ->  delivery result for our send
void meshUiOnSent(const char *v) {
  const char *c = strchr(v, ',');
  if (!c) return;
  const char *r = c + 1;
  // the outbound copy is already in the ring; just surface the verdict
  (void)r;
}

// ==========================================================================
// actions
// ==========================================================================
static void startRadio() {
  mshStarted = true;
  mlogHead = 0; mlogCount = 0; mlogGen++;
  mshLogMs = millis();
  strcpy(mshStage, "off");
  uiSendLink("ct62 mon on");      // the S3 mirrors its console to us ...
  uiSendLink("ct62 mesh");        // ... then walks the launcher and boots it
  uiGoScreen(SCR_MESHLOG);
}

// stop Meshtastic and hold the C3 in reset, so the radio load is off and the tab
// goes back to its start prompt.  Reached from the last row of the node list.
static void shutDownRadio() {
  uiSendLink("ct62 mon off");
  uiSendLink("ct62 hold");
  mshStarted = false;
  strcpy(mshStage, "off");
  mlogHead = 0; mlogCount = 0; mlogGen++;
  mshSel = 0; mshScroll = 0;
  uiGoScreen(SCR_MESH);
}

static void openDetail(int i) {
  if (i < 0 || i >= mshNodes) return;
  curPeer = mshId[i];
  detSel  = 0;
  uiGoScreen(SCR_MESHDETAIL);
}

static void openThread() {
  markRead(curPeer);
  msgScroll = 0;
  uiGoScreen(SCR_MESHTHREAD);
}

static void composeTo() {
  const int ni = nodeIndex(curPeer);
  char title[40];
  snprintf(title, sizeof(title), "To %s",
           ni >= 0 ? (mshLong[ni][0] ? mshLong[ni] : mshName[ni]) : "node");
  uiComposeOpen(title, "");
}

static void detailActivate() {
  switch (detSel) {
    case 0: composeTo(); break;
    case 1: openThread(); break;
    case 2: strcpy(mshStage, "link"); uiSendLink("msh"); uiSendLink("mshpoll"); drawDetail(false); break;
    case 3: uiGoScreen(SCR_MESH); break;
  }
}

// ==========================================================================
// screen entry + draw (main.cpp's goScreen calls the Begin* ones)
// ==========================================================================
void meshUiBeginList()   { tft.fillScreen(TFT_BLACK); uiDrawStatus(true); drawList(true); }
void meshUiEnterFromMenu() {
  // Re-entering the tab must NOT restart the radio.  If it is already up we just
  // show the list again, and poll for anything that arrived while we were away.
  // Only a fresh boot - or an explicit "Shut down radio" - brings the prompt back.
  uiGoScreen(SCR_MESH);
  if (mshStarted) uiSendLink("mshpoll");
}
void meshUiBeginLog()    { tft.fillScreen(TFT_BLACK); uiDrawStatus(true); drawLog(true); }
void meshUiBeginLogo()   { drawLogo(); }
void meshUiBeginDetail() { tft.fillScreen(TFT_BLACK); uiDrawStatus(true); drawDetail(true); }
void meshUiBeginThread() { tft.fillScreen(TFT_BLACK); uiDrawStatus(true); drawThread(true); }

void meshUiDrawList(bool f)   { drawList(f); }
void meshUiDrawLog(bool f)    { drawLog(f); }
void meshUiDrawLogo()         { drawLogo(); }
void meshUiDrawDetail(bool f) { drawDetail(f); }
void meshUiDrawThread(bool f) { drawThread(f); }

// ==========================================================================
// input
// ==========================================================================
void meshUiEncoder(int d) {
  Screen s = uiCurrentScreen();
  if (s == SCR_MESH) {
    if (!mshStarted) return;
    mshSel += d;
    if (mshSel < 0) mshSel = 0;
    if (mshSel > mshNodes + 1) mshSel = mshNodes + 1;   // last row is "Meshtastic BT"
    drawList(false);
  } else if (s == SCR_MESHDETAIL) {
    detSel += d;
    if (detSel < 0) detSel = 0;
    if (detSel >= DET_ROWS) detSel = DET_ROWS - 1;
    drawDetail(false);
  } else if (s == SCR_MESHTHREAD) {
    msgScroll += d;
    if (msgScroll < 0) msgScroll = 0;
    drawThread(false);
  }
}

void meshUiClick() {
  Screen s = uiCurrentScreen();
  if (s == SCR_MESH) {
    if (!mshStarted)                 startRadio();
    else if (mshSel == mshNodes + 1) {                 // Meshtastic Bluetooth on/off
      mshBtOn = !mshBtOn;
      uiSendLink(mshBtOn ? "mshbt on" : "mshbt off");
      drawList(false);
    }
    else if (mshSel >= mshNodes)     shutDownRadio();  // "Shut down radio"
    else if (mshNodes > 0)           openDetail(mshSel);
    else { strcpy(mshStage, "link"); uiSendLink("msh"); drawList(false); }
  } else if (s == SCR_MESHLOG) {
    uiSendLink("ct62 mon off");
    uiGoScreen(SCR_MENU);
  } else if (s == SCR_MESHLOGO) {
    uiGoScreen(SCR_MESH);
  } else if (s == SCR_MESHDETAIL) {
    detailActivate();
  } else if (s == SCR_MESHTHREAD) {
    composeTo();
  }
}

void meshUiBack() {
  Screen s = uiCurrentScreen();
  if      (s == SCR_MESHLOG)    { uiSendLink("ct62 mon off"); uiGoScreen(SCR_MENU); }
  else if (s == SCR_MESHLOGO)   { uiGoScreen(SCR_MESH); }
  else if (s == SCR_MESHDETAIL) { uiGoScreen(SCR_MESH); }
  else if (s == SCR_MESHTHREAD) { uiGoScreen(SCR_MESHDETAIL); }
  else                          { uiGoScreen(SCR_MENU); }
}

bool meshUiTouch(int x, int y) {
  (void)x;
  Screen s = uiCurrentScreen();
  if (s == SCR_MESH) {
    if (!mshStarted) { startRadio(); return true; }
    const int top = HEADER_H + 60;
    if (y >= top) {
      int i = (y - top) / MSH_ROW_H;
      if (i >= 0 && i < MSH_ROWS) {
        int idx = mshScroll + i;
        if (idx < mshNodes)  { mshSel = idx; openDetail(idx); return true; }
        if (idx == mshNodes) { mshSel = idx; shutDownRadio(); return true; }
        if (idx == mshNodes + 1) {                       // Meshtastic BT on/off
          mshSel = idx;
          mshBtOn = !mshBtOn;
          uiSendLink(mshBtOn ? "mshbt on" : "mshbt off");
          drawList(false);
          return true;
        }
      }
    }
    return true;
  }
  if (s == SCR_MESHDETAIL) {
    const int top = HEADER_H + 52;
    if (y >= top) {
      int i = (y - top) / ROW_H;
      if (i >= 0 && i < DET_ROWS) { detSel = i; detailActivate(); return true; }
    }
    return true;
  }
  if (s == SCR_MESHTHREAD) { composeTo(); return true; }
  return false;                                  // log / logo: main.cpp handles them
}

// ==========================================================================
// per-loop housekeeping (main.cpp calls this every pass)
// ==========================================================================
void meshUiTick() {
  Screen s = uiCurrentScreen();

  if (s == SCR_MESHLOG) {
    static uint32_t sGen = 0, lastMs = 0;
    if (mlogGen != sGen && (uint32_t)(millis() - lastMs) > 150) {
      sGen = mlogGen; lastMs = millis();
      drawLog(false);
    }
    // never sit here forever: the S3 switches the mirror off itself when the
    // sequence ends, but a radio that never answers must not trap us either
    if (!strcmp(mshStage, "fail") || (uint32_t)(millis() - mshLogMs) > 45000u) {
      uiSendLink("ct62 mon off");
      mshStarted = true;
      mshLogoMs  = millis();
      uiGoScreen(SCR_MESHLOGO);
    }
  } else if (s == SCR_MESHLOGO) {
    if ((uint32_t)(millis() - mshLogoMs) > MSH_LOGO_MS) uiGoScreen(SCR_MESH);
  }
  mshTickMs = millis();
}

// ==========================================================================
// the keyboard's OK, when it was opened for a mesh message
// ==========================================================================
void meshUiComposeDone(const char *text) {
  if (text && *text) {
    addMsg(curPeer, 1, text);        // optimistic local copy (the S3 acks it)
    sendMeshText(text);
  }
  uiGoScreen(SCR_MESHTHREAD);
}

// ==========================================================================
// one-line radio state, for the CYD's Info page
// ==========================================================================
const char *meshUiState() {
  if (!mshStarted)                return "CT62 held in reset";
  if (!strcmp(mshStage, "ready")) return "CT62 Meshtastic ready";
  if (!strcmp(mshStage, "fail"))  return "CT62 no answer";
  if (!strcmp(mshStage, "off"))   return "CT62 held in reset";
  return "CT62 starting ...";
}

// The status bar's LoRa badge.  Green once Meshtastic is actually up (a session
// is live or being established); red when the radio is held in reset, has never
// been started, or failed to answer.
bool meshUiRadioOn() {
  if (!mshStarted) return false;
  return (!strcmp(mshStage, "ready")  || !strcmp(mshStage, "config") ||
          !strcmp(mshStage, "link")   || !strcmp(mshStage, "mesh"));
}





