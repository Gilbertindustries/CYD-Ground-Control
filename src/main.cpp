// ==========================================================================
// CYD GCS - Ground Control Station for the ESP32-CYD (ESP32-2432S028R)
//
// Streams telemetry from an ExpressLRS TX Backpack (which forwards CRSF
// telemetry as UDP broadcast on port 14550) and renders a live HUD with an
// artificial horizon plus battery / GPS / link / flight-mode readouts.
//
//  * WiFi: connect to the backpack's own AP (ExpressLRS TX Backpack ...,
//    pass "expresslrs", gw 10.0.0.1) or to any home/hotspot network the
//    backpack also joined. Up to 8 networks are remembered in NVS and the
//    boot sequence rejoins them in priority order (last joined first). A WiFi
//    screen + on-screen keyboard lets you pick/enter any network.
//  * Telemetry: CRSF frames parsed from UDP 14550 (see src/crsf.h).
//  * Input: Pico rotary encoder + button over UART1 (src/input_link.h) AND
//    the resistive touch screen both work.
// ==========================================================================

#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include "input_link.h"
#include "crsf.h"
#include "msp.h"
#include "mavlink.h"
#include "horizon.h"
#include "worldmap.h"
#include "msc_link.h"

// dual-core: telemetry ingest runs on a FreeRTOS task pinned to core 0 while
// the Arduino loopTask (core 1) owns the display + input.
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

// ---------------- touch (separate SPI bus) ----------------------------------
static constexpr int8_t TOUCH_CLK  = 25;
static constexpr int8_t TOUCH_MISO = 39;
static constexpr int8_t TOUCH_MOSI = 32;
static constexpr int8_t TOUCH_CS   = 33;
static constexpr int32_t TS_MINX = 200, TS_MAXX = 3700, TS_MINY = 240, TS_MAXY = 3800;

// ---------------- layout ----------------------------------------------------
static constexpr int SCREEN_W = 320;
static constexpr int SCREEN_H = 240;
static constexpr int HEADER_H = 24;                 // top status bar
static constexpr int ROW_H    = 22;                 // list rows (wifi screen)
#define FW_VER  "v0.3"                               // firmware version (splash + Info page)
static constexpr uint32_t DIM_MS = 120000;           // auto-dim after 2 min without input
// ---------------- theme (dark = default; toggled in the Menu, kept in NVS) ---
// gDark flips the shared palette in one place: instead of rewriting every draw
// call site, the common colour constants are redefined here (after TFT_eSPI /
// horizon.h have already expanded their own fixed styling) so all existing
// fillScreen/fillRect/setTextColor calls follow the theme automatically.
// The horizon gauge and the navy splash keep their branding in both modes.
static bool gDark = true;                        // false = light theme (white bg)

#define COL_LINE  (gDark ? 0x1082 : 0xD6FF)      // selected-row fill
#define COL_MUTED (gDark ? 0x8410 : 0x632C)      // secondary text
#define COL_SOFT  (gDark ? 0xC618 : 0x4228)      // tertiary text
#define COL_DIM   (gDark ? 0x3186 : 0x8410)      // disabled text
#define COL_ACC   (gDark ? 0xFBE0 : 0xC300)      // amber accent (dark orange in light)
#define COL_BAD   (gDark ? 0xF986 : 0xD800)      // red
#define COL_GOOD  (gDark ? 0x07E0 : 0x03E0)      // green (darker on white)

#undef TFT_BLACK
#define TFT_BLACK    (gDark ? 0x0000 : 0xFFFF)   // page background
#undef TFT_WHITE
#define TFT_WHITE    (gDark ? 0xFFFF : 0x0000)   // primary text / map coastline
#undef TFT_DARKGREY
#define TFT_DARKGREY (gDark ? 0x7BEF : 0xD69A)   // status-bar background
#undef TFT_SILVER
#define TFT_SILVER   (gDark ? 0xC618 : 0x8410)   // secondary text / outlines
#undef TFT_CYAN
#define TFT_CYAN     (gDark ? 0x07FF : 0x001F)   // map "own" pin (blue on white)

// telemetry / backpack
static constexpr uint16_t TLM_PORT = 14550;         // ELRS backpack UDP port
static constexpr uint32_t TLM_STALE_MS = 2000;      // no frames -> "no link"
static constexpr uint32_t WIFI_CONNECT_TIMEOUT = 15000;

// GCS (Pico-measured) battery icon range. The Pico sends "bat:<volts>" every
// 5 s from an ADC behind a 2x divider (3.3 V ref => 0..6.6 V readable). These
// two clamp the icon's 0..100 % fill; tune them to your pack (1S LiPo shown).
static constexpr float BATT_FULL  = 4.20f;
static constexpr float BATT_EMPTY = 3.30f;

// ---------------- screens ---------------------------------------------------
enum Screen { SCR_SPLASH, SCR_WIFI, SCR_KEYS, SCR_HUD, SCR_MENU, SCR_NET, SCR_PARAMS, SCR_CMDS, SCR_MAP,
              SCR_TLM, SCR_LEDS, SCR_NUM, SCR_PTUNE, SCR_PALL, SCR_KNOWN, SCR_SETTINGS, SCR_INFO, SCR_MESH, SCR_MESHLOG, SCR_MESHLOGO, SCR_MSC };

// telemetry source (menu-switchable; persisted in NVS)
enum TlmSource { TLM_CRSF = 0, TLM_MSP = 1, TLM_MAVLINK = 2 };
static TlmSource tlmSource = TLM_CRSF;
static const char *tlmSourceName(TlmSource s) {
  switch (s) {
    case TLM_MSP:     return "MSP";
    case TLM_MAVLINK: return "MAVLink";
    default:          return "CRSF";
  }
}

// telemetry transport (menu-switchable; persisted in NVS)
//   TLM_UDP   listen on the port, accept any sender (ELRS backpack broadcast)
//   TLM_UDPIP listen on the port, accept ONLY from the configured host IP
//   TLM_TCP   connect as a client to host:port (mavlink-router etc.)
enum TlmTransport { TLM_UDP = 0, TLM_UDPIP = 1, TLM_TCP = 2 };
static TlmTransport tlmTransport = TLM_UDP;
static const char *tlmTransportName(TlmTransport t) {
  switch (t) {
    case TLM_UDPIP: return "UDP+IP";
    case TLM_TCP:   return "TCP";
    default:        return "UDP";
  }
}

// ---------------- state -----------------------------------------------------
static SPIClass touchSPI(VSPI);
static XPT2046_Touchscreen ts(TOUCH_CS);
static TFT_eSPI tft;
static Preferences prefs;
static WiFiUDP udp;

static Screen scr = SCR_SPLASH;
static Telemetry tlm;

// telemetry shared between the core-0 ingest task and the core-1 UI:
// core 0 writes `tlm` in pollUdp(); core 1 reads a snapshot in the HUD path.
// Held only for a struct copy on the reader side, so the cores never stall
// each other (networking doesn't block on a repaint, and vice versa).
static SemaphoreHandle_t tlmMux = nullptr;
static inline void tlmLock()   { if (tlmMux) xSemaphoreTake(tlmMux, portMAX_DELAY); }
static inline void tlmUnlock() { if (tlmMux) xSemaphoreGive(tlmMux); }
static inline void tlmSnapshot(Telemetry &out) { tlmLock(); out = tlm; tlmUnlock(); }

// wifi creds
static char ssid[33] = {0};
static char pass[65] = {0};
static bool haveCreds = false;
static uint32_t wifiStartMs = 0;
static bool wifiConnecting = false;
// remembered Wi-Fi networks (NVS): boot tries them in order (most recently
// joined first) and the WiFi list marks them so a tap joins without a password
static constexpr int MAX_KNOWN = 8;
struct KnownNet { char ssid[33]; char pass[65]; };
static KnownNet known[MAX_KNOWN];
static int knownCount = 0;
static int tryIdx = -1;   // boot auto-try index; -1 = manual join (never auto-jumps)
static int knownSel = 0;               // cursor on the Known networks page
static Screen joinBackScr = SCR_WIFI;  // where a failed join attempt returns

// wifi scan list
static constexpr int MAX_NETS = 24;
struct Net { char ssid[33]; int32_t rssi; uint8_t ch; bool open; };
static Net nets[MAX_NETS];
static int netCount = 0;
static int netSel = 0;
static int netScroll = 0;
static bool scanning = false;
static uint32_t scanStartMs = 0;

// keyboard
static char kbBuf[65] = {0};       // password being typed
static int kbLen = 0;
static int kbCursor = 0;           // index into keyboard grid
static char kbTargetSsid[33];      // network being joined
enum KbTarget : uint8_t { KB_SSID = 0, KB_PARAM_SEARCH = 1 };
static KbTarget kbTgt = KB_SSID;   // what the keyboard is editing right now

// telemetry submenu / LED submenu / numeric keypad state
static int tlmSel = 0;
static int ledSel = 0;
static bool ledOn[2] = { false, false };   // LED1 red, LED2 green (pico_fw.py)
enum NumTarget : uint8_t { NUM_TLM_PORT, NUM_TLM_HOST };
static NumTarget numTarget = NUM_TLM_PORT;
static char numBuf[18] = {0};
static int numLen = 0;
static int numCursor = 0;

// menu
static int menuSel = 0;
static int netMenuSel = 0;      // Network submenu selection
static int setSel = 0;          // Settings submenu selection
static int briLevel = 100;      // backlight % (NVS "bri")
static int briPrev = 100;       // brightness when the edit started (cancel)
static bool briEdit = false;    // Settings brightness row in adjust mode
static bool autoDim = true;     // dim the backlight after DIM_MS idle (NVS "adim")
static bool dimmed = false;
static uint32_t lastInputMs = 0;
static bool mscActive = false;  // MSC mode owns UART0 (921600)
static int scanFail = 0;        // consecutive failed wifi scans (auto-retry)

// parameters screen state
struct ParamDef { const char *id; const char *label; float mn, mx, step; int dec; const char *unit; };
static const ParamDef PARAMS[] = {
  // id                 label              min    max        step   dec  unit
  { "CRUISE_SPEED",     "Cruise speed",    0.1f,  25.0f,     0.1f,  1,   "m/s" },
  { "CRUISE_THROTTLE",  "Cruise throttle", 0.0f,  100.0f,    1.0f,  0,   "%"   },
  { "BATT_CAPACITY",    "Batt capacity",   0.0f,  100000.0f, 100.0f,0,   "mAh" },
  { "FENCE_ENABLE",     "Fence enable",    0.0f,  1.0f,      1.0f,  0,   ""    },
  { "SYSID_THIS_MAV",   "System ID",       1.0f,  255.0f,    1.0f,  0,   ""    },
};
static constexpr int NPARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);
static int paramSel = 0;        // selected row (row NPARAMS is "Back")
static bool paramEditing = false;
static float paramEditVal = 0;
// Parameters submenu + full parameter list (Mission Planner style)
static int pmSel = 0;           // submenu selection
static int pallSel = 0;         // 0 = search row, 1..n = row in the current list
static int pallScroll = 0;
static bool pallEdit = false;
static int pallEditRow = 0;
static float pallEditVal = 0;
static char pallFilter[24] = {0};
// ---- categories ------------------------------------------------------------
// ArduPilot names every parameter PREFIX_NAME (ATC_RAT_PIT_P, BATT_CAPACITY,
// SERVO1_FUNCTION, ...). The prefix before the first '_' is the natural group,
// so the page is a two-level browser: a scrollable list of GROUPS, drilled into
// one group's parameters. A search flattens the whole table regardless of group.
#define PALL_CATS 40
static char pallCatTab[PALL_CATS][9];        // group labels ("ATC", "SERVO1", ...)
static uint16_t pallCatCnt[PALL_CATS];       // parameters in each group
static int  pallCatN = 0;
static int  pallMode = 0;                    // 0 = group list, 1 = params list
static int  pallGroup = -1;                  // -1 = ALL, else index into pallCatTab
static uint32_t pallCatGen = 0;              // paramStoreGen at the last rebuild
static uint32_t pallCatMs = 0;

// commands screen state
static int cmdSel = 0;

// find a cached PARAM_VALUE by id (returns store index or -1)
// paramStore lives outside Telemetry (see crsf.h); both accessors take the
// telemetry mutex themselves - never call them while holding it.
static int paramCacheIdx(const char *id) {
  int r = -1;
  tlmLock();
  for (int i = 0; i < paramStoreCount; i++)
    if (strncmp(paramStore[i].id, id, 16) == 0) { r = i; break; }
  tlmUnlock();
  return r;
}
static bool paramSlotAt(int i, ParamSlot &out) {
  if (i < 0) return false;
  bool ok = false;
  tlmLock();
  if (i < paramStoreCount) { out = paramStore[i]; ok = true; }
  tlmUnlock();
  return ok;
}
// display/step rules from the MAV_PARAM_TYPE reported by the vehicle
static int paramDec(uint8_t ty) {          // decimals for display
  switch (ty) {                            // 1..6 = integer types, 8 = REAL32
    case 1: case 2: case 3: case 4: case 5: case 6: return 0;
    default: return 2;
  }
}
static float paramStep(uint8_t ty) {       // encoder adjust per detent
  return paramDec(ty) == 0 ? 1.0f : 0.1f;
}

// telemetry socket state (transport / port / host come from the Telemetry menu;
// when the UI changes one it sets tlmReopenReq and the core-0 ingest task
// restarts the socket, so the cores never touch each other's sockets)
static bool udpOpen = false;
static WiFiClient tcp;                 // TCP mode: client connection to host:port
static bool tcpUp = false;
static uint32_t lastTcpTry = 0;
static volatile bool tlmReopenReq = false;
static uint16_t tlmPort = TLM_PORT;
static IPAddress tlmHost;               // UDP+IP source filter / TCP connect target
// RX diagnostics for the Telemetry menu status footer: datagram count + last
// sender, so "packets never arrive" vs "arrive but don't parse" is visible
static uint32_t udpRxPkts = 0;
static IPAddress tlmLastRip;

// MAVLink uplink (GCS -> vehicle via the backpack). Target = the sender of the
// telemetry we receive (captured in pollUdp), so it works both on the
// backpack's own AP and on a shared home network. Guarded by tlmMux.
static IPAddress uplinkIp;
static bool uplinkOk = false;
static uint8_t mavSeq = 0;                     // MAVLink TX sequence counter
static uint32_t lastGcsHbMs = 0;
static constexpr uint8_t MAV_GCS_SYSID  = 255;
static constexpr uint8_t MAV_GCS_COMPID = 190;   // MAV_COMP_ID_MISSIONPLANNER

// input link (Pico)
static uint32_t linkLastMs = 0;
static bool linkSeen = false, linkUpShown = false, linkHbSeen = false;
static char rxLine[256]; static uint8_t rxLen = 0; static bool rxOverflow = false; static int linkPos = 0;

// ---- Meshtastic tab (fed by the S3 over the link, "msh:" lines) -------------
// The CYD never talks to the radio: the S3 runs the Meshtastic proto handshake
// and forwards what it found (see src/gcsio-fw/gcsio_main.cpp).
//   msh:boot,<stage>   off|launcher|mesh|link|config|ready|fail
//   msh:info,<node>,<fw>,<cnt>            our node num, firmware, nodedb count
//   msh:node,<num>,<short>,<snr>,<hop>,<fav>
//   msh:end,<cnt>
static char     mshStage[14] = "off";
static char     mshNode[12]  = "";      // radio's node number, hex
static char     mshFw[24]    = "";      // firmware version
static int      mshCount     = 0;       // nodedb count the S3 reported
#define MSH_MAX  32
static uint32_t mshId[MSH_MAX];
static char     mshName[MSH_MAX][7];
static float    mshSnr[MSH_MAX];
static uint8_t  mshHop[MSH_MAX], mshFav[MSH_MAX];
static int      mshNodes = 0, mshScroll = 0;   // nodes received / list scroll
static uint32_t mshMs = 0;                     // when the last msh: line arrived
#define MSH_ROW_H 14                            // node-row pitch (font 1)
#define MSH_ROWS  9                             // visible node rows
#define MSH_LINES 16                            // dirty-gated line slots

// ---- Meshtastic boot console -----------------------------------------------
// Starting the radio is:  ct62 mon on  ->  ct62 mesh  ->  (ready)  ct62 mon off
// The S3 mirrors its own console to us while that runs, so the bring-up is
// watched on the device exactly as it appears in a terminal.
#define MLOG_LINES 14                            // visible log rows
#define MLOG_LEN   56
static char     mlog[MLOG_LINES][MLOG_LEN];
static int      mlogHead = 0, mlogCount = 0;     // ring, newest at mlogHead-1
static uint32_t mlogGen  = 0;                    // bumped per new line
static bool     mshStarted = false;              // has the user said "yes"?
// The splash that plays once the MODEM has finished booting (inside the
// Meshtastic tab - never on the CYD's own power-on).
#define MSH_GREEN    0x2F4D                      // brand green, RGB565
#define MSH_LOGO_MS  1800
static uint32_t mshLogoMs = 0;
static uint32_t mshLogMs  = 0;                   // when the boot console opened

// GCS battery reported by the Pico ("bat:<volts>" / "bat:charging_started" /
// "bat:charge_stopped"), for the header icon
static float gcsBattV = 0;
static bool gcsBattSeen = false;
static bool gcsCharging = false;
static uint32_t gcsBattMs = 0;

// GCS operator position from the Pico's GPS module
// ("gps:<lat>,<lon>,<sats>,<hdop>" at 1 Hz, or "gps:nofix")
static bool gcsFix = false;
static double gcsLat = 0, gcsLon = 0;
static int gcsSats = 0;
static float gcsHdop = 0;
static uint32_t gcsFixMs = 0;

// touch gesture tracking
static bool tDown = false; static int16_t downX = 0, downY = 0;
static int startScroll = 0; static int dragDist = 0;

// ---------------- forward decls --------------------------------------------
// ---- FC status alerts (Mission Planner style) -----------------------------
// STATUSTEXT severity decides colour and how long the banner stays on screen:
// EMERGENCY/ALERT/CRITICAL/ERROR hold 12 s in red, WARNING holds 7 s in amber;
// NOTICE/INFO/DEBUG never pop up (they would cover the HUD constantly).
// Declared up here because the input handlers dismiss the banner.
static uint32_t alertTrigSeq = 0;        // .seq of the message on screen
static uint32_t alertTrigMs  = 0;        // millis() when that message went up
static uint32_t alertHoldMs  = 0;        // how long that message holds it

// banner geometry (shared by the painter and the "is it covered?" tests)
#define ALERT_BY   (HEADER_H + 6)        // 4 px in from each side, 20 px per line
static int alertH(int n) { return 6 + n * 20; }

static bool alertWorthy(uint8_t sev) { return sev <= TLM_SEV_WARNING; }
static bool alertsVisible() {
  if (!alertHoldMs) return false;
  // signed compare so the test survives millis() wrapping
  return (int32_t)(millis() - alertTrigMs) < (int32_t)alertHoldMs;
}
static void alertsDismiss() { alertHoldMs = 0; }

static void goScreen(Screen s);
static void drawStatus(bool force = false);
static String fitWide(const String &s, int maxW);
static int paramSeenCount();
static void drawWifiList();
static void drawKnown();
static void knownJoin(int i);
static void drawSettings();
static void settingsActivate();
static void drawInfo();
static void drawMsc();
static void drawKeys();
static void kbSyncCursor();
static void numSyncCursor();
static void drawHud(bool force);
static void drawMenu();
static void pollTouch();
static void startTlmTask();
static void drawNetMenu();
static void drawParams();
static void drawCmds();
static void drawMap();
static void drawMesh(bool force);
static void drawMeshLog(bool force);
static void drawMeshLogo();
static void mlogPush(const char *s);
static void handleMsh(const char *v);
static void netActivate();
static void paramsActivate();
static void cmdsActivate();
static void paramsEnter();
static void pollInputLink();
static void startScan();
static void pollScan();
static void beginConnect(const char *s, const char *p);
static void pollConnect();
static void tlmSocketOpen();
static void pollTlm();
static void drawTlmMenu();
static void drawLeds();
static void drawNumPad();
static void tlmActivate();
static void ledActivate();
static void numKeyAt(int k);
static void drawParamsMenu();
static void pmenuActivate();
static void drawPall();
static void pallActivate();
static void pallEnter();
static int pallCount();
// group label of a parameter id: the prefix before the first '_' (max 8 chars,
// or the whole id for short names like "FORMAT_VERSION" -> "FORMAT")
static void pallGroupOf(const char *id, char *out) {
  int n = 0;
  while (id[n] && id[n] != '_' && n < 8) { out[n] = id[n]; n++; }
  out[n] = 0;
}

// Rebuild the sorted, de-duplicated group table (+ per-group counts) from the
// store. CALL WITH tlmMux HELD.
static void pallCatsRebuildL() {
  pallCatN = 0;
  memset(pallCatCnt, 0, sizeof(pallCatCnt));
  for (int i = 0; i < paramStoreCount; i++) {
    char g[9];
    pallGroupOf(paramStore[i].id, g);
    if (!g[0]) continue;
    int at = 0;                                  // sorted unique insert
    while (at < pallCatN && strcmp(pallCatTab[at], g) < 0) at++;
    if (at < pallCatN && strcmp(pallCatTab[at], g) == 0) {   // known group
      pallCatCnt[at]++;                         // counts are <= 1536, no overflow
      continue;
    }
    if (pallCatN >= PALL_CATS) continue;
    for (int k = pallCatN; k > at; k--) {
      memcpy(pallCatTab[k], pallCatTab[k - 1], 9);
      pallCatCnt[k] = pallCatCnt[k - 1];
      pallCatCnt[k - 1] = 0;
    }
    memcpy(pallCatTab[at], g, 9);
    pallCatCnt[at] = 1;
    pallCatN++;
  }
  if (pallGroup >= pallCatN) pallGroup = -1;      // group vanished (re-list)
}

// does this id belong to the browsed group? CALL WITH tlmMux HELD
static bool pallCatMatchL(int i) {
  if (pallGroup < 0 || pallGroup >= pallCatN) return true;        // ALL
  char g[9];
  pallGroupOf(paramStore[i].id, g);
  return strcmp(g, pallCatTab[pallGroup]) == 0;
}

// A search is GLOBAL: typing "BATT" should find every matching parameter no
// matter which group is browsed, which is what makes search useful at all.
// Without a filter the browsed group applies. CALL WITH tlmMux HELD.
static bool pallMatchL(int i) {
  if (!pallFilter[0]) return pallCatMatchL(i);
  const char *h = paramStore[i].id;
  const char *n = pallFilter;
  for (; *h; h++) {                       // case-insensitive substring
    const char *a = h, *b = n;
    while (*a && *b && tolower((unsigned char)*a) == tolower((unsigned char)*b)) { a++; b++; }
    if (!*b) return true;
  }
  return false;
}

static int pallCount() {
  tlmLock();
  int n = 0;
  for (int i = 0; i < paramStoreCount; i++) if (pallMatchL(i)) n++;
  tlmUnlock();
  return n;
}

// The list shows parameter ROWS either when a group is drilled into or when a
// search is active (a search always flattens the table).
static inline bool pallShowParams() { return pallFilter[0] != 0 || pallMode == 1; }

// number of selectable rows below the search row
static int pallRows() {
  if (!pallShowParams()) return pallCatN + 1;   // "ALL" + one row per group
  return pallCount();
}

static int pallResolve(int sel, ParamSlot *out);
static void menuActivate();
static void wifiSelect();
static void kbTypeAtCursor();

// ==========================================================================
// credentials (NVS): up to MAX_KNOWN remembered networks + theme/telemetry
// ==========================================================================
static void saveCreds(const char *s, const char *p);   // defined below
// index of a remembered network (ssid match) or -1
static int knownIdx(const char *s) {
  for (int i = 0; i < knownCount; i++)
    if (strcmp(known[i].ssid, s) == 0) return i;
  return -1;
}
// write the whole remembered list back to NVS (keys kwn / ks0..ks7 / kp0..kp7)
static void knownPersist() {
  prefs.begin("gcs", false);
  prefs.putInt("kwn", knownCount);
  for (int i = 0; i < MAX_KNOWN; i++) {
    char ks[8], kp[8];
    snprintf(ks, sizeof(ks), "ks%d", i);
    snprintf(kp, sizeof(kp), "kp%d", i);
    if (i < knownCount) {
      prefs.putString(ks, known[i].ssid);
      prefs.putString(kp, known[i].pass);
    } else {
      prefs.remove(ks); prefs.remove(kp);
    }
  }
  prefs.end();
}
// successful join -> move that network to the front (boot order = last used)
static void knownPromote(const char *s, const char *p) {
  int i = knownIdx(s);
  if (i < 0) { saveCreds(s, p); return; }   // safety: remember it now
  if (i == 0) return;
  KnownNet tmp = known[i];
  memmove(&known[1], &known[0], sizeof(KnownNet) * i);
  known[0] = tmp;
  knownPersist();
}
static void loadCreds() {
  prefs.begin("gcs", true);
  int n = prefs.getInt("kwn", -1);
  knownCount = 0;
  if (n > 0) {
    if (n > MAX_KNOWN) n = MAX_KNOWN;
    for (int i = 0; i < n; i++) {
      char ks[8], kp[8];
      snprintf(ks, sizeof(ks), "ks%d", i);
      snprintf(kp, sizeof(kp), "kp%d", i);
      String s = prefs.getString(ks, "");
      if (s.length() == 0 || s.length() > 32) continue;
      String p = prefs.getString(kp, "");
      strncpy(known[knownCount].ssid, s.c_str(), 32); known[knownCount].ssid[32] = 0;
      strncpy(known[knownCount].pass, p.c_str(), 64);  known[knownCount].pass[64] = 0;
      knownCount++;
    }
  } else if (n < 0) {
    // migration: the old single-network keys become entry 0
    String s = prefs.getString("ssid", "");
    if (s.length() > 0 && s.length() < 32) {
      String p = prefs.getString("pass", "");
      strncpy(known[0].ssid, s.c_str(), 32); known[0].ssid[32] = 0;
      strncpy(known[0].pass, p.c_str(), 64); known[0].pass[64] = 0;
      knownCount = 1;
    }
  }
  int src = prefs.getInt("tlm", 0);
  gDark = prefs.getBool("dkm", true);   // dark theme unless it was turned off
  int tr = prefs.getInt("tsp", 0);      // transport
  int po = prefs.getInt("tpt", TLM_PORT);
  uint32_t ho = prefs.getUInt("tip", 0);
  briLevel = prefs.getInt("bri", 100);
  autoDim = prefs.getBool("adim", true);
  prefs.end();
  if (briLevel < 5 || briLevel > 100) briLevel = 100;
  if (src >= 0 && src <= 2) tlmSource = (TlmSource)src;
  if (tr >= 0 && tr <= 2) tlmTransport = (TlmTransport)tr;
  if (po >= 1 && po <= 65535) tlmPort = (uint16_t)po;
  tlmHost = IPAddress(ho);
  if (knownCount > 0) {
    if (n < 0) knownPersist();               // migrated legacy keys: persist now
    strncpy(ssid, known[0].ssid, 31); ssid[31] = 0;
    strncpy(pass, known[0].pass, 64); pass[64] = 0;
    haveCreds = true;
  }
}

// telemetry source: cycle CRSF -> MSP -> MAVLink -> CRSF, and persist
static void cycleTlmSource() {
  tlmSource = (TlmSource)(((int)tlmSource + 1) % 3);
  // reset freshness so the HUD doesn't show stale frames from the old source,
  // and drop the parameter store so a different vehicle can't be mixed in
  tlmLock();
  memset(&tlm, 0, sizeof(tlm));
  paramStoreCount = 0;
  paramSeenReset();
  tlmUnlock();
  prefs.begin("gcs", false);
  prefs.putInt("tlm", (int)tlmSource);
  prefs.end();
  Serial.printf("[tlm] source -> %s\n", tlmSourceName(tlmSource));
}

// transport: cycle UDP -> UDP+IP -> TCP; the socket is restarted by the
// ingest task (tlmReopenReq) so we never touch sockets across cores
static void tlmApplyTransport() {
  tlmTransport = (TlmTransport)(((int)tlmTransport + 1) % 3);
  tlmLock(); memset(&tlm, 0, sizeof(tlm)); tlmUnlock();   // drop stale frames
  prefs.begin("gcs", false);
  prefs.putInt("tsp", (int)tlmTransport);
  prefs.end();
  tlmReopenReq = true;
  Serial.printf("[tlm] transport -> %s\n", tlmTransportName(tlmTransport));
}
static void tlmSetPort(uint16_t p) {
  tlmPort = p;
  prefs.begin("gcs", false);
  prefs.putInt("tpt", (int)p);
  prefs.end();
  tlmReopenReq = true;
  Serial.printf("[tlm] port -> %u\n", tlmPort);
}
static void tlmSetHost(const IPAddress &a) {
  tlmHost = a;
  prefs.begin("gcs", false);
  prefs.putUInt("tip", (uint32_t)a);
  prefs.end();
  tlmReopenReq = true;
  Serial.printf("[tlm] host -> %s\n", tlmHost.toString().c_str());
}

// one-line link status for the Telemetry menu footer (refreshed by loop() only
// when the text changes)
static String tlmStatusStr() {
  if (tlmTransport == TLM_TCP)
    return tcpUp ? "status: tcp connected" : "status: tcp connecting..";
  if (!udpOpen) return "status: socket down";
  if (tlm.anyMs && (millis() - tlm.anyMs) < TLM_STALE_MS) {
    String s = "status: recv ";                 // parse working: show the sender
    s += tlmLastRip.toString();
    return s;
  }
  if (udpRxPkts == 0)                           // nothing at the socket at all
    return (tlmTransport == TLM_UDPIP) ? "status: waiting for host"
                                       : "status: listening (0 pkts)";
  String s = "status: pkts " + String(udpRxPkts);   // datagrams arrived but none
  if (tlmSource == TLM_MAVLINK)                 // produced fresh telemetry
    s += " ok " + String(mavOkCt) + " bad " + String(mavBadCt);
  return s;
}
// remember a network (dedupe by ssid, append otherwise, drop the oldest
// when full) and make it the current connect target. Every manual join calls
// this, so the list order tracks what you actually use.
static void saveCreds(const char *s, const char *p) {
  tryIdx = -1;                         // a manual join stops any boot auto-try
  int i = knownIdx(s);
  if (i < 0) {
    if (knownCount < MAX_KNOWN) {
      i = knownCount++;
    } else {
      memmove(&known[0], &known[1], sizeof(KnownNet) * (MAX_KNOWN - 1));
      i = MAX_KNOWN - 1;
    }
  }
  strncpy(known[i].ssid, s, 32); known[i].ssid[32] = 0;
  strncpy(known[i].pass, p, 64); known[i].pass[64] = 0;
  knownPersist();
  strncpy(ssid, s, 31); ssid[31] = 0;
  strncpy(pass, p, 64); pass[64] = 0;
  haveCreds = true;
}
// persist the theme choice (NVS key "dkm") so it survives a power cycle
static void saveDark() {
  prefs.begin("gcs", false);
  prefs.putBool("dkm", gDark);
  prefs.end();
}
// backlight brightness (LEDC PWM on TFT_BL) + persistence
static int briDuty(int pct) { if (pct < 0) pct = 0; if (pct > 100) pct = 100; return (255 * pct) / 100; }
static void applyBrightness() { ledcWrite(TFT_BL, briDuty(dimmed ? 8 : briLevel)); }
static void saveBri()  { prefs.begin("gcs", false); prefs.putInt("bri", briLevel); prefs.end(); }
static void saveAuto() { prefs.begin("gcs", false); prefs.putBool("adim", autoDim); prefs.end(); }
// wipe EVERY remembered network (Network submenu)
static void forgetCreds() {
  prefs.begin("gcs", false);
  prefs.putInt("kwn", 0);
  for (int i = 0; i < MAX_KNOWN; i++) {
    char ks[8], kp[8];
    snprintf(ks, sizeof(ks), "ks%d", i);
    snprintf(kp, sizeof(kp), "kp%d", i);
    prefs.remove(ks); prefs.remove(kp);
  }
  prefs.remove("ssid"); prefs.remove("pass");   // legacy single-network keys
  prefs.end();
  knownCount = 0;
  ssid[0] = pass[0] = 0; haveCreds = false; tryIdx = -1;
  WiFi.disconnect(true);
}
// ==========================================================================
// WiFi: scan / connect / UDP telemetry socket
// ==========================================================================
static void startScan() {
  if (scanning) return;                 // already running (double-entry guard)
  scanning = true;
  scanStartMs = millis();
  WiFi.scanDelete();
  WiFi.scanNetworks(true);          // async
}

static void pollScan() {
  if (!scanning) return;
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) {
    if (millis() - scanStartMs > 20000) { scanning = false; WiFi.scanDelete(); }
    return;
  }
  scanning = false;
  if (n < 0) {                          // scan FAILED (radio busy / off-channel):
    if (netCount == 0 && scanFail < 3) { scanFail++; startScan(); }   // keep old
    else if (scr == SCR_WIFI) drawWifiList();                        // list, retry
    return;                                                     // a few times
  }
  scanFail = 0;
  netCount = 0;
  if (n > 0) {
    for (int i = 0; i < n && netCount < MAX_NETS; i++) {
      Net &x = nets[netCount];
      String s = WiFi.SSID(i);
      if (s.length() == 0 || s.length() > 32) continue;
      strncpy(x.ssid, s.c_str(), 32); x.ssid[32] = 0;
      x.rssi  = WiFi.RSSI(i);
      x.ch    = WiFi.channel(i);
      x.open  = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
      netCount++;
    }
  }
  // sort by RSSI desc
  for (int a = 0; a < netCount; a++)
    for (int b = a + 1; b < netCount; b++)
      if (nets[b].rssi > nets[a].rssi) { Net t = nets[a]; nets[a] = nets[b]; nets[b] = t; }
  if (netSel >= netCount) netSel = netCount ? netCount - 1 : 0;
  if (scr == SCR_WIFI) drawWifiList();
}

// (Re)start the telemetry socket for the current transport/port/host. Called
// once WiFi is up (pollConnect) and again from the ingest task whenever the
// Telemetry menu changes a setting (tlmReopenReq).
static void tlmSocketOpen() {
  if (udpOpen) { udp.stop(); udpOpen = false; }   // tear down whatever is open
  tcp.stop(); tcpUp = false;
  uplinkOk = false;
  if (tlmTransport == TLM_TCP) {
    if (!mscActive) Serial.printf("[tlm] tcp mode -> %s:%u\n", tlmHost.toString().c_str(), tlmPort);
    return;                                        // pollTlm() drives the connect
  }
  if (tlmTransport == TLM_UDPIP) {                 // target known from settings
    uplinkIp = tlmHost;
    uplinkOk = true;
  }
  if (udp.begin(tlmPort)) {
    udpOpen = true;
    if (!mscActive) Serial.printf("[tlm] udp listening on %u (%s)\n", tlmPort, tlmTransportName(tlmTransport));
  }
}

static void beginConnect(const char *s, const char *p) {
  wifiConnecting = true;
  wifiStartMs = millis();
  Serial.printf("[wifi] connecting to \"%s\"\n", s);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.disconnect(false, false);
  delay(50);
  WiFi.begin(s, p);
}

static void pollConnect() {
  if (!wifiConnecting) return;
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) {
    wifiConnecting = false;
    Serial.printf("[wifi] connected, ip %s gw %s\n",
                  WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str());
    knownPromote(ssid, pass);         // last-used jumps to the front (boot order)
    tryIdx = -1;
    tlmSocketOpen();
    startTlmTask();                    // hand telemetry ingest to core 0
    goScreen(SCR_HUD);                 // full redraw clears any joining text
  } else if (millis() - wifiStartMs > WIFI_CONNECT_TIMEOUT) {
    wifiConnecting = false;
    WiFi.disconnect(false, false);
    if (tryIdx >= 0 && tryIdx + 1 < knownCount) {
      // boot auto-try: move on to the next remembered network
      tryIdx++;
      strncpy(ssid, known[tryIdx].ssid, 31); ssid[31] = 0;
      strncpy(pass, known[tryIdx].pass, 64);  pass[64] = 0;
      Serial.printf("[wifi] next remembered network %d/%d\n", tryIdx + 1, knownCount);
      beginConnect(ssid, pass);
      return;
    }
    tryIdx = -1;
    Serial.println("[wifi] connect timeout");
    goScreen(joinBackScr);           // back to where the join started (known page / list)
  }
}

// feed one block of raw bytes to the active protocol parser (tlmMux held)
static void tlmFeed(const uint8_t *buf, int n, uint32_t now) {
  switch (tlmSource) {
    case TLM_MSP:     mspParseBuffer(&tlm, buf, n, now);     break;
    case TLM_MAVLINK: mavlinkParseBuffer(&tlm, buf, n, now); break;
    default:          crsfParseBuffer(&tlm, buf, n, now);    break;
  }
}

// Called only from the core-0 ingest task. Drains whichever transport is
// active; the whole drain runs under the telemetry mutex because the parsers
// write straight into the shared `tlm`.
static void pollTlm() {
  if (tlmReopenReq) { tlmReopenReq = false; tlmSocketOpen(); }

  if (tlmTransport == TLM_TCP) {
    if (!tcpUp) {
      // (re)connect every few seconds; needs a configured host
      if (tlmHost != IPAddress(0, 0, 0, 0) && (millis() - lastTcpTry) > 4000) {
        lastTcpTry = millis();
        if (!mscActive) Serial.printf("[tlm] tcp connecting %s:%u...\n", tlmHost.toString().c_str(), tlmPort);
        if (tcp.connect(tlmHost, tlmPort, 1000)) {
          tcpUp = true; uplinkOk = true;
          if (!mscActive) Serial.println("[tlm] tcp connected");
        } else {
          tcp.stop();
        }
      }
      return;
    }
    if (!tcp.connected()) {
      tcpUp = false; uplinkOk = false; tcp.stop();
      if (!mscActive) Serial.println("[tlm] tcp closed");
      return;
    }
    while (tcp.available()) {
      uint8_t buf[512];
      int n = tcp.read(buf, sizeof(buf));
      if (n <= 0) break;
      tlmLock(); tlmFeed(buf, n, millis()); tlmUnlock();
    }
    return;
  }

  // UDP modes (broadcast / configured-source filter)
  if (!udpOpen) return;
  tlmLock();
  static uint8_t rxBuf[1472];              // full MTU: senders may batch many
  int pkt = udp.parsePacket();             // frames into a single datagram
  while (pkt > 0) {
    IPAddress rip = udp.remoteIP();
    udpRxPkts++; tlmLastRip = rip;         // diagnostics for the status footer
    int len = pkt < (int)sizeof(rxBuf) ? pkt : (int)sizeof(rxBuf);
    int r = udp.read(rxBuf, len);
    // UDP+IP: ignore packets from anyone except the configured host
    bool accept = (tlmTransport != TLM_UDPIP) || (rip == tlmHost);
    if (r > 0 && accept) {
      uplinkIp = rip; uplinkOk = true;   // remember sender as uplink target
      tlmFeed(rxBuf, r, millis());
    }
    pkt = udp.parsePacket();
  }
  tlmUnlock();
}

// ---- MAVLink uplink (commands / parameters / GCS heartbeat) ----------------
// True when a command would actually be transmitted (used by the UI to show
// a "no link" hint instead of silently doing nothing).
static bool mavReady() {
  if (tlmSource != TLM_MAVLINK) return false;
  if (tlmTransport == TLM_TCP) return tcpUp;
  return udpOpen && uplinkOk;
}

// TX accounting. `mavSend` used to ignore every return value, so a socket
// failure was indistinguishable from a delivered frame - the Commands page
// happily reported "sent" and then waited for an ACK that could never come.
// These counters make a dead uplink visible instead of silent.
static uint32_t mavTxOk   = 0;    // frames handed to the socket successfully
static uint32_t mavTxFail = 0;    // beginPacket/write/endPacket failed

// Transmit one payload over the shared UDP socket. Serialized against the
// core-0 RX task by the telemetry mutex (which also guards the seq counter).
static void mavSend(uint32_t msgid, const uint8_t *pl, uint8_t plen) {
  if (tlmSource != TLM_MAVLINK) return;
  uint8_t buf[64];
  tlmLock();
  if (tlmTransport == TLM_TCP) {
    if (!tcpUp) { tlmUnlock(); mavTxFail++; return; }
    int len = mavBuildFrame(buf, msgid, pl, plen, mavSeq, MAV_GCS_SYSID, MAV_GCS_COMPID);
    mavSeq++;
    if (tcp.write(buf, len) == (size_t)len) mavTxOk++; else mavTxFail++;
  } else {
    if (!udpOpen || !uplinkOk) { tlmUnlock(); mavTxFail++; return; }
    int len = mavBuildFrame(buf, msgid, pl, plen, mavSeq, MAV_GCS_SYSID, MAV_GCS_COMPID);
    mavSeq++;
    // ARP may not have resolved yet on the very first frames after WiFi comes
    // up, and those fail here rather than on the radio - exactly the frames a
    // first Arm attempt depends on.
    if (!udp.beginPacket(uplinkIp, tlmPort)) { mavTxFail++; tlmUnlock(); return; }
    size_t wr = udp.write(buf, len);
    if (udp.endPacket() == 0 || wr != (size_t)len) mavTxFail++; else mavTxOk++;
  }
  tlmUnlock();
}

// GCS HEARTBEAT so ArduPilot knows a ground station is present.
static void mavSendHeartbeat() {
  uint8_t pl[9] = {0, 0, 0, 0, 6, 8, 0, 4, 3};   // custom_mode=0, type=GCS(6),
                                                  // autopilot=INVALID(8), status=ACTIVE(4)
  mavSend(MAVLINK_MSG_ID_HEARTBEAT, pl, 9);
}

// COMMAND_LONG (target = the vehicle we heard a HEARTBEAT from).
// Wire order is fields sorted by size (largest first), so param1..param7 float
// come first, then command u16, then the three u8s. Verified against pymavlink:
//   p1@0 p2@4 p3@8 p4@12 p5@16 p6@20 p7@24 command@28 sys@30 comp@31 conf@32
static void mavCmdLongConf(uint16_t cmd, float p1, float p2, float p3,
                           float p4, float p5, float p6, float p7, uint8_t conf) {
  uint8_t pl[33];
  memcpy(pl + 0,  &p1, 4); memcpy(pl + 4,  &p2, 4); memcpy(pl + 8,  &p3, 4);
  memcpy(pl + 12, &p4, 4); memcpy(pl + 16, &p5, 4); memcpy(pl + 20, &p6, 4);
  memcpy(pl + 24, &p7, 4);
  pl[28] = cmd & 0xFF; pl[29] = (uint8_t)(cmd >> 8);   // command
  pl[30] = mavVehSysId;   // target_system
  pl[31] = mavVehCompId;  // target_component
  pl[32] = conf;          // confirmation
  mavSend(MAVLINK_MSG_ID_COMMAND_LONG, pl, 33);
}
static void mavCmdLong(uint16_t cmd, float p1, float p2, float p3,
                       float p4, float p5, float p6, float p7) {
  mavCmdLongConf(cmd, p1, p2, p3, p4, p5, p6, p7, 0);
}

// PARAM_SET (type must match the vehicle's stored type -> pass the type we
// learned from the matching PARAM_VALUE).
// Wire order sorts by ELEMENT size, so char[16] counts as 1-byte and sits with
// the other u8s in XML order after the float:
//   param_value@0 target_system@4 target_component@5 param_id@6 param_type@22
static void mavSetParam(const char *id, float val, uint8_t type) {
  uint8_t pl[23];
  memcpy(pl + 0, &val, 4);           // param_value (float, little-endian)
  pl[4] = mavVehSysId;               // target_system
  pl[5] = mavVehCompId;              // target_component
  memset(pl + 6, 0, 16);
  strncpy((char *)pl + 6, id, 15);   // param_id, null-padded to 16
  pl[22] = type;                     // param_type
  mavSend(MAVLINK_MSG_ID_PARAM_SET, pl, 23);
}

// PARAM_REQUEST_READ, by name (param_index = -1).
//   param_index@0 (int16) target_system@2 target_component@3 param_id@4
static void mavRequestParam(const char *id) {
  uint8_t pl[20];
  pl[0] = 0xFF; pl[1] = 0xFF;        // param_index = -1 -> request by name
  pl[2] = mavVehSysId;
  pl[3] = mavVehCompId;
  memset(pl + 4, 0, 16);
  strncpy((char *)pl + 4, id, 15);
  mavSend(MAVLINK_MSG_ID_PARAM_REQUEST_READ, pl, 20);
}


// PARAM_REQUEST_READ by index. Wire layout: param_index@0 (int16),
// target_system@2, target_component@3, param_id@4 (char[16], unused here).
// Those last 16 bytes are all zero, and MAVLink2 defines a frame as truncated
// when it just omits trailing zeros - so only the first 4 payload bytes are
// sent: a 16-byte frame instead of 32. That halves the uplink cost of every
// request, which is the scarce direction on an ELRS link.
static void mavRequestParamIdx(uint16_t idx) {
  uint8_t pl[4];
  pl[0] = idx & 0xFF; pl[1] = (uint8_t)(idx >> 8);
  pl[2] = mavVehSysId;
  pl[3] = mavVehCompId;
  mavSend(MAVLINK_MSG_ID_PARAM_REQUEST_READ, pl, 4);
}

// PARAM_REQUEST_LIST: ask the vehicle to stream EVERY parameter (full list).
static void mavRequestParamList() {
  uint8_t pl[2] = { mavVehSysId, mavVehCompId };
  mavSend(MAVLINK_MSG_ID_PARAM_REQUEST_LIST, pl, 2);
}

// ---- core-0 telemetry ingest task -----------------------------------------
// Drains + parses UDP 14550 off the UI core so a long HUD repaint can never
// stall the socket (and drop a burst of MAVLink frames). Started once WiFi is
// up (see pollConnect). pollUdp() drains every pending packet each call, so
// even a coarse scheduler tick can't back up the lwIP buffer.
static bool tlmTaskStarted = false;
// A MAVLink2 HEARTBEAT is a 21-byte frame. At 1 Hz that is ~21 B/s, which by
// itself exceeds what this ELRS uplink carries (~13 B/s measured: 2000 frames
// sent, 80 answered). Our own heartbeat was therefore starving the parameter
// walk AND intermittently dropping out, which is exactly what makes an
// autopilot with FS_GCS_ENABL set report a GCS failsafe. During a download it
// backs off to 0.2 Hz - still frequent enough that no FC treats us as gone -
// then returns to 1 Hz when the walk finishes.
static void tlmTask(void *) {
  for (;;) {
    pollTlm();
    // keep the vehicle aware of this GCS (MAVLink mode only)
    uint32_t hbMs = 1000;
    if (scr == SCR_PALL) {
      uint16_t w; int s2;
      tlmLock(); w = paramWant; s2 = paramSeenCount(); tlmUnlock();
      if (w == 0 || s2 < (int)w) hbMs = 5000;     // downloading: yield the link
    }
    if (tlmSource == TLM_MAVLINK && uplinkOk && (millis() - lastGcsHbMs) >= hbMs) {
      lastGcsHbMs = millis();
      mavSendHeartbeat();
    }
    vTaskDelay(1); // yield to the WiFi/idle tasks on core 0
  }
}
static void startTlmTask() {
  if (tlmTaskStarted) return;
  tlmTaskStarted = true;
  xTaskCreatePinnedToCore(tlmTask, "tlmIngest", 4096, nullptr, 2, nullptr, 0);
}

// ==========================================================================
// input link (Pico encoder + button) - same rt:/E: dialect as before
// ==========================================================================
static void onLinkBack();
static void onLinkClick();

static void onEncoder(int d) {
  lastInputMs = millis();              // any input wakes a dimmed screen
  if (d == 0) return;
  if (scr == SCR_WIFI) {
    if (netCount == 0) return;
    netSel += d;
    if (netSel < 0) netSel = 0;
    if (netSel >= netCount) netSel = netCount - 1;
    drawWifiList();
  } else if (scr == SCR_KNOWN) {
    if (knownCount > 0) {
      knownSel += d;
      if (knownSel < 0) knownSel = 0;
      if (knownSel >= knownCount) knownSel = knownCount - 1;
      drawKnown();
    }
  } else if (scr == SCR_SETTINGS) {
    if (briEdit) {
      briLevel += d * 5;                 // rotate = +/-5 %
      if (briLevel < 5) briLevel = 5;
      if (briLevel > 100) briLevel = 100;
      dimmed = false;
      applyBrightness();                 // live preview
      drawSettings();
    } else {
      setSel += d;
      if (setSel < 0) setSel = 0;
      if (setSel > 7) setSel = 7;
      drawSettings();
    }
  } else if (scr == SCR_KEYS) {
    int keys = 7 * 10 + 4;                 // see drawKeys(): 7 full rows + fn row
    kbCursor += d;
    while (kbCursor < 0) kbCursor += keys;
    kbCursor %= keys;
    kbSyncCursor();                        // repaint old + new cell only
  } else if (scr == SCR_MENU) {
    menuSel += d;
    if (menuSel < 0) menuSel = 0;
    if (menuSel > 6) menuSel = 6;
    drawMenu();
  } else if (scr == SCR_NET) {
    netMenuSel += d;
    if (netMenuSel < 0) netMenuSel = 0;
    if (netMenuSel > 4) netMenuSel = 4;
    drawNetMenu();
  } else if (scr == SCR_TLM) {
    tlmSel += d;
    if (tlmSel < 0) tlmSel = 0;
    if (tlmSel > 4) tlmSel = 4;
    drawTlmMenu();
  } else if (scr == SCR_LEDS) {
    ledSel += d;
    if (ledSel < 0) ledSel = 0;
    if (ledSel > 2) ledSel = 2;
    drawLeds();
  } else if (scr == SCR_NUM) {
    numCursor += d;
    while (numCursor < 0) numCursor += 15;
    numCursor %= 15;
    numSyncCursor();                        // repaint old + new cell only
  } else if (scr == SCR_PARAMS) {
    pmSel += d;
    if (pmSel < 0) pmSel = 0;
    if (pmSel > 2) pmSel = 2;
    drawParamsMenu();
  } else if (scr == SCR_PTUNE) {
    if (paramEditing) {
      const ParamDef &p = PARAMS[paramSel];
      paramEditVal += d * p.step;
      if (paramEditVal < p.mn) paramEditVal = p.mn;
      if (paramEditVal > p.mx) paramEditVal = p.mx;
    } else {
      paramSel += d;
      if (paramSel < 0) paramSel = 0;
      if (paramSel > NPARAMS) paramSel = NPARAMS;   // row NPARAMS == Back
    }
    drawParams();
  } else if (scr == SCR_PALL) {
    if (pallEdit) {
      ParamSlot sl;
      if (pallResolve(pallEditRow, &sl) >= 0) {
        pallEditVal += d * paramStep(sl.type);
        if (paramDec(sl.type) == 0) pallEditVal = roundf(pallEditVal);
      }
    } else {
      const int n = pallRows();
      pallSel += d;
      if (pallSel < 0) pallSel = 0;
      if (pallSel > n) pallSel = n;         // 0 = search row, 1..n = list rows
    }
    drawPall();
  } else if (scr == SCR_CMDS) {
    cmdSel += d;
    if (cmdSel < 0) cmdSel = 0;
    if (cmdSel > 4) cmdSel = 4;
    drawCmds();
  } else if (scr == SCR_MESH) {
    mshScroll += d;                        // scroll the node DB
    int maxTop = mshNodes - MSH_ROWS;
    if (maxTop < 0) maxTop = 0;
    if (mshScroll > maxTop) mshScroll = maxTop;
    if (mshScroll < 0) mshScroll = 0;
    drawMesh(false);
  } else if (scr == SCR_MAP) {
    goScreen(SCR_MENU);   // no rows here; any knob move exits
  }
  // SCR_HUD: rotate does nothing
}

static void onLinkClick() {
  lastInputMs = millis();
  if (scr == SCR_HUD) {
    if (alertsVisible()) { alertsDismiss(); return; }   // click clears the alert banner
    goScreen(SCR_MENU);
  } else if (scr == SCR_MENU) {
    menuActivate();
  } else if (scr == SCR_NET) {
    netActivate();
  } else if (scr == SCR_TLM) {
    tlmActivate();
  } else if (scr == SCR_LEDS) {
    ledActivate();
  } else if (scr == SCR_NUM) {
    numKeyAt(numCursor);
  } else if (scr == SCR_MESH) {
    if (!mshStarted) {                      // the prompt: click = YES, start it
      mshStarted = true;
      mlogHead = 0; mlogCount = 0; mlogGen++;
      mshLogMs = millis();
      strcpy(mshStage, "off");
      Serial1.println("ct62 mon on");       // mirror the S3's console to us
      Serial1.println("ct62 mesh");         // walk the launcher, boot it, read it
      goScreen(SCR_MESHLOG);
    } else {                                // already up: just re-read the node DB
      strcpy(mshStage, "link");
      Serial1.println("msh");
      drawMesh(false);
    }
  } else if (scr == SCR_MESHLOG) {
    Serial1.println("ct62 mon off");        // leave the console pane, stop mirroring
    goScreen(SCR_MENU);
  } else if (scr == SCR_MESHLOGO) {
    goScreen(SCR_MESH);                     // tap skips the splash
  } else if (scr == SCR_MAP) {
    goScreen(SCR_MENU);   // tap exits to menu
  } else if (scr == SCR_PARAMS) {
    pmenuActivate();
  } else if (scr == SCR_PTUNE) {
    paramsActivate();
  } else if (scr == SCR_PALL) {
    pallActivate();
  } else if (scr == SCR_CMDS) {
    cmdsActivate();
  } else if (scr == SCR_WIFI) {
    wifiSelect();
  } else if (scr == SCR_KNOWN) {
    knownJoin(knownSel);
  } else if (scr == SCR_SETTINGS) {
    if (briEdit) { briEdit = false; saveBri(); drawSettings(); }
    else settingsActivate();
  } else if (scr == SCR_KEYS) {
    kbTypeAtCursor();
  } else if (scr == SCR_SPLASH) {
    goScreen(SCR_WIFI);
  }
}

static void onLinkBack() {
  lastInputMs = millis();
  if (scr == SCR_MSC) {                 // leave MSC: unmount + restore debug port
    mscActive = false;
    mscEnd();
    Serial.end();
    Serial.begin(115200);
    goScreen(SCR_SETTINGS);
    return;
  }
  if (scr == SCR_SETTINGS && briEdit) {  // cancel brightness edit
    briEdit = false;
    briLevel = briPrev;
    applyBrightness();
    drawSettings();
    return;
  }
  if (scr == SCR_KNOWN) { goScreen(SCR_NET); return; }        // known list -> Network menu
  if (scr == SCR_SETTINGS) { goScreen(SCR_MENU); return; }
  if (scr == SCR_INFO) { goScreen(SCR_SETTINGS); return; }    // Info lives under Settings
  if (scr == SCR_NUM) { goScreen(SCR_TLM); return; }    // cancel numeric edit
  if (scr == SCR_KEYS) {                                // cancel keyboard
    goScreen(kbTgt == KB_PARAM_SEARCH ? SCR_PALL : SCR_WIFI);
    return;
  }
  if (scr == SCR_PTUNE && paramEditing) {               // cancel an edit first
    paramEditing = false; drawParams(); return;
  }
  if (scr == SCR_PALL && pallEdit) {
    pallEdit = false; drawPall(); return;
  }
  if (scr == SCR_PALL) {
    // one level at a time: save nothing, just step back out of the browser
    if (pallFilter[0]) { pallFilter[0] = 0; pallMode = 0; pallGroup = -1;
                         pallSel = 0; pallScroll = 0; drawPall(); return; }
    if (pallMode == 1) { pallMode = 0; pallGroup = -1;
                         pallSel = 1; pallScroll = 0; drawPall(); return; }
    goScreen(SCR_PARAMS); return;
  }
  if (scr == SCR_PARAMS) { goScreen(SCR_MENU); return; }          // submenu -> menu
  if (scr == SCR_PTUNE || scr == SCR_PALL) { goScreen(SCR_PARAMS); return; }
  if (scr == SCR_LEDS) { goScreen(SCR_SETTINGS); return; }    // LEDs live under Settings
  if (scr == SCR_NET) { goScreen(SCR_SETTINGS); return; }     // Network lives under Settings
  if (scr == SCR_CMDS || scr == SCR_MAP ||
      scr == SCR_TLM  || scr == SCR_MESH) { goScreen(SCR_MENU); return; }
  if (scr == SCR_MESHLOG) { Serial1.println("ct62 mon off"); goScreen(SCR_MENU); return; }
  if (scr == SCR_MESHLOGO) { goScreen(SCR_MESH); return; }     // hold skips the splash
  if (scr == SCR_MENU) { goScreen(SCR_HUD); return; }
  if (scr == SCR_WIFI) {
    goScreen(WiFi.status() == WL_CONNECTED ? SCR_HUD : SCR_NET);  // never get stuck
    return;
  }
  if (scr == SCR_HUD) goScreen(SCR_WIFI);               // long-press: pick network
}

// ==========================================================================
// Meshtastic tab - everything it shows is fed by the S3 over the link
// ==========================================================================
// See the `msh:` protocol note next to the msh* globals; the S3 side that
// actually reads the radio is c3Proto() in src/gcsio-fw/gcsio_main.cpp.
#define MSH_LINE_MAX 64
static char     mshCache[MSH_LINES][MSH_LINE_MAX];
static uint16_t mshCacheCol[MSH_LINES];           // cached colour per slot

// One dirty-gated line: repaints its strip only when the text OR the colour
// changed, so a static screen (or a repeated `msh:` burst) pushes zero pixels -
// the same rule the rest of the UI follows.
static void mshRow(int slot, int x, int y, int font, const char *txt, uint16_t col) {
  if (slot < 0 || slot >= MSH_LINES) return;
  if (strcmp(mshCache[slot], txt) == 0 && mshCacheCol[slot] == col) return;
  strncpy(mshCache[slot], txt, MSH_LINE_MAX - 1);
  mshCache[slot][MSH_LINE_MAX - 1] = 0;
  mshCacheCol[slot] = col;
  tft.fillRect(0, y, SCREEN_W, (font == 2) ? 18 : 12, TFT_BLACK);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(col, TFT_BLACK);
  if (*txt) tft.drawString(txt, x, y, font);
}

// ---- the mirrored console pane --------------------------------------------
// Colour-code the S3's console so a glance finds the interesting line: faults
// red, `mesh:` amber, `proto:` cyan, the C3 link dim, milestones green.
static uint16_t mlogColor(const char *s) {
  if (!strncmp(s, "!!", 2))                                  return COL_BAD;
  if (strstr(s, "CRASH")   || strstr(s, "COLLAPSE") ||
      strstr(s, "no answer") || strstr(s, "EMPTY") ||
      strstr(s, "failed")  || strstr(s, "error"))            return COL_BAD;
  if (!strncmp(s, "===", 3))                                 return COL_ACC;
  if (strstr(s, "SUCCESS") || strstr(s, "ready"))            return COL_GOOD;
  if (!strncmp(s, "proto<", 6))                              return COL_SOFT;
  if (!strncmp(s, "proto:", 6))                              return TFT_CYAN;
  if (!strncmp(s, "mesh:", 5))                               return COL_ACC;
  if (!strncmp(s, "C3<", 3) || !strncmp(s, "C3>", 3) ||
      !strncmp(s, "C3 ", 3))                                 return COL_MUTED;
  return TFT_SILVER;
}

static void mlogPush(const char *s) {
  strncpy(mlog[mlogHead], s, MLOG_LEN - 1);
  mlog[mlogHead][MLOG_LEN - 1] = 0;
  mlogHead = (mlogHead + 1) % MLOG_LINES;
  if (mlogCount < MLOG_LINES) mlogCount++;
  mlogGen++;
}

// The S3's console while it starts the radio: oldest at the top, newest at the
// bottom, tiny font - a terminal pane.  Per-line dirty gating (mshRow), so a
// burst of log lines only repaints the rows that actually changed.
static void drawMeshLog(bool force) {
  if (force) { memset(mshCache, 0, sizeof(mshCache)); memset(mshCacheCol, 0, sizeof(mshCacheCol)); }

  mshRow(0, 4, HEADER_H + 2, 2, "Meshtastic boot", COL_ACC);

  const char *st = mshStage;
  uint16_t    sc = COL_ACC;
  if      (!strcmp(mshStage, "ready"))    { st = "ready";                      sc = COL_GOOD; }
  else if (!strcmp(mshStage, "fail"))     { st = "no answer - check the link";  sc = COL_BAD;  }
  else if (!strcmp(mshStage, "config"))   { st = "reading config ...";          sc = COL_ACC;  }
  else if (!strcmp(mshStage, "link"))     { st = "opening the proto link ...";  sc = COL_ACC;  }
  else if (!strcmp(mshStage, "launcher")) { st = "launcher [SELECT APP]";       sc = COL_ACC;  }
  else if (!strcmp(mshStage, "mesh"))     { st = "booting meshtastic ...";      sc = COL_ACC;  }
  else                                    { st = "starting ...";                sc = COL_ACC;  }
  char b[MLOG_LEN];
  snprintf(b, sizeof(b), "%s", st);
  mshRow(1, 4, HEADER_H + 20, 1, b, sc);

  const int top   = HEADER_H + 32;
  const int pitch = 12;
  const int first = (mlogCount < MLOG_LINES) ? 0 : mlogHead;
  for (int i = 0; i < MLOG_LINES; i++) {
    if (i < mlogCount) snprintf(b, sizeof(b), "%s", mlog[(first + i) % MLOG_LINES]);
    else               b[0] = 0;
    mshRow(2 + i, 2, top + i * pitch, 1, b, *b ? mlogColor(b) : TFT_SILVER);
  }
}

// --------------------------------------------------------------------------
// Meshtastic splash
// --------------------------------------------------------------------------
// Plays once the MODEM has finished booting - i.e. on the way out of the boot
// console, before the node list.  This is part of the Meshtastic tab, not the
// CYD's own power-on, which keeps its navy splash.
static void drawMeshLogo() {
  tft.fillScreen(TFT_BLACK);
  drawStatus(true);                              // status bar back on top

  // the mark: a green badge with the "M" (two peaks) knocked out of it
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
}

static void drawMesh(bool force) {
  if (force) { memset(mshCache, 0, sizeof(mshCache)); memset(mshCacheCol, 0, sizeof(mshCacheCol)); }

  char b[MSH_LINE_MAX];

  mshRow(0, 4, HEADER_H + 2, 2, "Meshtastic", COL_ACC);

  // Entry state: nothing is read from the radio until the user says yes, so a
  // deliberate start is always explicit (and never a pointless read of a chip
  // that is still held in reset).
  if (!mshStarted) {
    const char *st = mshStage;
    uint16_t    sc = COL_ACC;
    if      (!strcmp(mshStage, "ready")) { st = "already up";        sc = COL_GOOD; }
    else if (!strcmp(mshStage, "off"))   { st = "radio held in reset"; sc = COL_MUTED; }
    else                                 { st = "state unknown yet";  sc = COL_MUTED; }
    mshRow(1, 4, HEADER_H + 34, 2, "Start Meshtastic?", TFT_WHITE);
    snprintf(b, sizeof(b), "%s", st);
    mshRow(2, 4, HEADER_H + 58, 1, b, sc);
    mshRow(3, 4, SCREEN_H - 10, 1, "click:yes     hold:no", COL_MUTED);
    // make sure the node list underneath is gone
    for (int i = 4; i < MSH_LINES; i++) mshRow(i, 4, 100 + (i - 4) * MSH_ROW_H, 1, "", TFT_SILVER);
    return;
  }

  // boot / link stage, colour-coded so "what is it doing" reads at a glance
  const char *st = mshStage;
  uint16_t    sc = COL_ACC;
  if      (!strcmp(mshStage, "ready"))    { st = "ready";                      sc = COL_GOOD; }
  else if (!strcmp(mshStage, "fail"))     { st = "no answer - check the link";  sc = COL_BAD;  }
  else if (!strcmp(mshStage, "off"))      { st = "radio is held in reset";      sc = COL_MUTED; }
  else if (!strcmp(mshStage, "config"))   { st = "reading config ...";          sc = COL_ACC;  }
  else if (!strcmp(mshStage, "link"))     { st = "opening the proto link ...";  sc = COL_ACC;  }
  else if (!strcmp(mshStage, "launcher")) { st = "launcher [SELECT APP]";       sc = COL_ACC;  }
  else if (!strcmp(mshStage, "mesh"))     { st = "booting meshtastic ...";      sc = COL_ACC;  }
  snprintf(b, sizeof(b), "%s", st);
  mshRow(1, 4, HEADER_H + 20, 2, b, sc);

  // the node list header - the app's "NODES" strip, plus who *we* are
  snprintf(b, sizeof(b), "NODES %d   %s   fw %s", mshCount,
           mshNode[0] ? mshNode : "-", mshFw[0] ? mshFw : "-");
  mshRow(2, 4, HEADER_H + 40, 2, b, TFT_SILVER);

  // one row per node, app style: our own is marked ">" and highlighted
  const int      top = HEADER_H + 60;
  const uint32_t me  = (uint32_t)strtoul(mshNode, NULL, 16);
  for (int i = 0; i < MSH_ROWS; i++) {
    const int idx = mshScroll + i;
    bool mine = false;
    if (idx < mshNodes) {
      mine = (mshId[idx] == me);
      snprintf(b, sizeof(b), "%c%04X %-6s %6.1f dB  %uh%s",
               mine ? '>' : ' ', (unsigned)(mshId[idx] & 0xFFFF), mshName[idx],
               mshSnr[idx], (unsigned)mshHop[idx], mshFav[idx] ? " *" : "");
    } else {
      b[0] = 0;
    }
    mshRow(3 + i, 4, top + i * MSH_ROW_H, 1, b, (idx < mshNodes && mine) ? COL_ACC : TFT_SILVER);
  }

  // footer: how to drive it + where we are in the list
  if (mshNodes > MSH_ROWS)
    snprintf(b, sizeof(b), "click:boot/refresh  hold:menu   %d-%d/%d",
             mshScroll + 1, mshScroll + MSH_ROWS, mshNodes);
  else
    snprintf(b, sizeof(b), "click:boot/refresh   hold:menu");
  mshRow(3 + MSH_ROWS, 4, SCREEN_H - 10, 1, b, COL_MUTED);
}

// parse one "msh:" payload (the text after "msh:")
static void handleMsh(const char *v) {
  mshMs = millis();

  if (!strncmp(v, "boot,", 5)) {
    strncpy(mshStage, v + 5, sizeof(mshStage) - 1);
    mshStage[sizeof(mshStage) - 1] = 0;
    if (scr == SCR_MESH)    drawMesh(false);
    if (scr == SCR_MESHLOG) {
      drawMeshLog(false);
      if (!strcmp(mshStage, "ready")) {       // modem booted: stop, splash, then the UI
        Serial1.println("ct62 mon off");
        mshStarted = true;
        mshLogoMs = millis();
        goScreen(SCR_MESHLOGO);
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
    strncpy(mshNode, t, sizeof(mshNode) - 1);   mshNode[sizeof(mshNode) - 1] = 0;
    strncpy(mshFw, c1 + 1, sizeof(mshFw) - 1);  mshFw[sizeof(mshFw) - 1] = 0;
    mshCount = atoi(c2 + 1);
    mshNodes = 0; mshScroll = 0;            // a fresh info starts a fresh DB
    if (scr == SCR_MESH) drawMesh(false);
    return;
  }

  if (!strncmp(v, "node,", 5)) {
    if (mshNodes >= MSH_MAX) return;
    char t[72]; strncpy(t, v + 5, sizeof(t) - 1); t[sizeof(t) - 1] = 0;
    char *f[5] = {0}; int nf = 0; char *q = t;
    while (nf < 5 && q) {
      f[nf++] = q;
      char *c = strchr(q, ',');
      if (c) { *c = 0; q = c + 1; } else q = NULL;
    }
    if (nf < 5) return;
    mshId[mshNodes]  = (uint32_t)strtoul(f[0], NULL, 16);
    strncpy(mshName[mshNodes], f[1], 6); mshName[mshNodes][6] = 0;
    mshSnr[mshNodes] = atof(f[2]);
    mshHop[mshNodes] = (uint8_t)atoi(f[3]);
    mshFav[mshNodes] = (uint8_t)atoi(f[4]);
    mshNodes++;
    if (scr == SCR_MESH) drawMesh(false);
    return;
  }

  if (!strncmp(v, "end,", 4)) {
    mshCount = atoi(v + 4);
    if (scr == SCR_MESH) drawMesh(false);
    return;
  }
}

static void handleLinkMsg(const char *m) {
  linkSeen = true; linkLastMs = millis();
  if (strcmp(m, "rp_ok") == 0)         { linkPos = 0; return; }
  if (strcmp(m, "rt_max") == 0)        { onEncoder(21 - linkPos); linkPos = 0; return; }
  if (strcmp(m, "rt_min") == 0)        { onEncoder(-21 - linkPos); linkPos = 0; return; }
  if (strcmp(m, "rt_click") == 0)      { linkPos = 0; onLinkClick(); return; }
  if (strcmp(m, "rt_long_click") == 0) { linkPos = 0; onLinkBack(); return; }
  if (strcmp(m, "hb") == 0 || strcmp(m, "HB") == 0) { linkHbSeen = true; return; }
  // GCS battery messages from the Pico:
  //   "bat:4.12"             -> voltage reading
  //   "bat:charging_started" -> charging began
  //   "bat:charge_stopped"   -> charging ended
  if (m[0] == 'b' && m[1] == 'a' && m[2] == 't' && m[3] == ':') {
    const char *v = m + 4;
    if      (strcmp(v, "charging_started") == 0) gcsCharging = true;
    else if (strcmp(v, "charge_stopped")   == 0) gcsCharging = false;
    else {                                        // numeric voltage
      gcsBattV = atof(v);
      gcsBattMs = millis();
      gcsBattSeen = true;
    }
    if (scr != SCR_SPLASH) drawStatus();   // refresh the header battery icon
    return;
  }
  // GCS operator GPS fix from the Pico's GPS module:
  //   "gps:51.5074,-0.1278,9,0.9"  lat,lon,sats,hdop   or   "gps:nofix"
  if (m[0] == 'g' && m[1] == 'p' && m[2] == 's' && m[3] == ':') {
    const char *v = m + 4;
    gcsFixMs = millis();                       // Pico GPS is reporting (even nofix)
    if (strcmp(v, "nofix") == 0) { gcsFix = false; return; }
    char *end;
    double la = strtod(v, &end);
    if (end == v || *end != ',') return;
    const char *p = end + 1;
    double lo = strtod(p, &end);
    if (end == p || *end != ',') return;
    p = end + 1;
    long sa = strtol(p, &end, 10);
    if (end == p || *end != ',') return;
    float hd = (float)strtod(end + 1, NULL);
    gcsLat = la; gcsLon = lo; gcsSats = (int)sa; gcsHdop = hd;
    gcsFix = (sa > 0) && (fabs(la) > 0.00001 || fabs(lo) > 0.00001);
    return;
  }
  // the S3 reports its own crash on the boot after it: "alert:<sev>,<text>"
  if (m[0] == 'a' && m[1] == 'l' && m[2] == 'e' && m[3] == 'r' && m[4] == 't' && m[5] == ':') {
    const char *v = m + 6;
    uint8_t     sev = TLM_SEV_ERROR;
    const char *txt = v;
    char *c = strchr(v, ',');
    if (c) {                                     // "<sev>,<text>" (sev optional)
      char t[8]; int n = (int)(c - v);
      if (n > 7) n = 7;
      memcpy(t, v, (size_t)n); t[n] = 0;
      sev = (uint8_t)atoi(t);
      txt = c + 1;
    }
    if (*txt) {                                  // pop it up in the HUD alert banner
      tlmLock();
      tlmPushAlert(&tlm, sev, (const uint8_t *)txt, (int)strlen(txt), millis());
      tlmUnlock();
    }
    return;
  }
  // the S3's own console, mirrored while the radio boots ("ct62 mon on")
  if (m[0] == 'l' && m[1] == 'o' && m[2] == 'g' && m[3] == ':') { mlogPush(m + 4); return; }
  // Meshtastic tab, fed by the S3 (see src/gcsio-fw/gcsio_main.cpp)
  if (m[0] == 'm' && m[1] == 's' && m[2] == 'h' && m[3] == ':') { handleMsh(m + 4); return; }
  if (m[0] == 'r' && m[1] == 't' && m[2] == ':') {
    int n = atoi(m + 3); onEncoder(n - linkPos); linkPos = n; return;
  }
  // legacy Arduino dialect
  if (m[0] == 'E' && m[1] == ':')       onEncoder(atoi(m + 2));
  else if (m[0] == 'S' && m[1] == '\0') onLinkClick();
  else if (m[0] == 'B' && m[1] == ':')  onLinkBack();
}

static void pollInputLink() {
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (c == '\n' || c == '\r') {
      if (rxLen > 0 && !rxOverflow) {
        rxLine[rxLen] = '\0';
        // the Pico bundles messages: several '|'-separated events per line,
        // e.g. "rt:3|rt_click|gps:51.5,-0.1,9,0.9" - split and dispatch each
        char *p = rxLine;
        while (p) {
          char *bar = strchr(p, '|');
          if (bar) *bar = '\0';
          if (*p) handleLinkMsg(p);
          p = bar ? bar + 1 : NULL;
        }
      }
      rxLen = 0;
      rxOverflow = false;
    } else if (rxLen < sizeof(rxLine) - 1) {
      rxLine[rxLen++] = c;
    } else {
      rxOverflow = true;   // over-long line: discard it whole (would be corrupt)
    }
  }
}

static bool linkUp() {
  if (!linkSeen) return false;
  if (!linkHbSeen) return true;
  return (millis() - linkLastMs) < INPUT_LINK_TIMEOUT_MS;
}
// ==========================================================================
// navigation / actions
// ==========================================================================
static void goScreen(Screen s) {
  scr = s;
  // force: the screen was just cleared, so the header must repaint once (and
  // bump uiGen so the hud/map caches below know their pixels are gone too)
  if (s == SCR_WIFI)   { netSel = 0; netScroll = 0; scanFail = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawWifiList(); startScan(); }
  else if (s == SCR_KEYS) { tft.fillScreen(TFT_BLACK); drawStatus(true); drawKeys(); }
  else if (s == SCR_MENU) { menuSel = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawMenu(); }
  else if (s == SCR_HUD)  { tft.fillScreen(TFT_BLACK); drawStatus(true); drawHud(true); }
  else if (s == SCR_NET)   { netMenuSel = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawNetMenu(); }
  else if (s == SCR_PARAMS){ pmSel = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawParamsMenu(); }
  else if (s == SCR_PTUNE){ paramSel = 0; paramEditing = false; tft.fillScreen(TFT_BLACK); drawStatus(true); paramsEnter(); drawParams(); }
  else if (s == SCR_PALL) { tft.fillScreen(TFT_BLACK); drawStatus(true); pallEnter(); drawPall(); }
  else if (s == SCR_CMDS)  { cmdSel = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawCmds(); }
  else if (s == SCR_MAP)   { tft.fillScreen(TFT_BLACK); drawStatus(true); drawMap(); }
  else if (s == SCR_TLM)   { tlmSel = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawTlmMenu(); }
  else if (s == SCR_LEDS)  { ledSel = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawLeds(); }
  else if (s == SCR_NUM)   { tft.fillScreen(TFT_BLACK); drawStatus(true); drawNumPad(); }
  else if (s == SCR_KNOWN) { knownSel = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawKnown(); }
  else if (s == SCR_SETTINGS) { setSel = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawSettings(); }
  else if (s == SCR_INFO)     { tft.fillScreen(TFT_BLACK); drawStatus(true); drawInfo(); }
  else if (s == SCR_MESH)     { mshScroll = 0; tft.fillScreen(TFT_BLACK); drawStatus(true); drawMesh(true); }
  else if (s == SCR_MESHLOG)  { tft.fillScreen(TFT_BLACK); drawStatus(true); drawMeshLog(true); }
  else if (s == SCR_MESHLOGO) { drawMeshLogo(); }
  else if (s == SCR_MSC) {
    mscBegin();                           // mount the SD card (HSPI)
    tft.fillScreen(TFT_BLACK); drawStatus(true); drawMsc();
    Serial.flush();
    Serial.end();
    Serial.setRxBufferSize(1024);         // headroom for streamed PUT frames
    Serial.begin(MSC_BAUD);
    mscActive = true;
    lastInputMs = millis();
  }
}

static void wifiSelect() {
  if (netCount == 0) return;
  joinBackScr = SCR_WIFI;             // a failed join returns to the wifi list
  Net &n = nets[netSel];
  int ki = knownIdx(n.ssid);
  if (ki >= 0 && !n.open && known[ki].pass[0]) {   // remembered: join now
    tryIdx = -1;                        // manual join never auto-jumps
    beginConnect(n.ssid, known[ki].pass);
  } else if (n.open) {
    saveCreds(n.ssid, "");              // also remembers open networks
    beginConnect(n.ssid, "");
  } else {
    strncpy(kbTargetSsid, n.ssid, 32); kbTargetSsid[32] = 0;
    kbLen = 0; kbBuf[0] = 0; kbCursor = 0;
    goScreen(SCR_KEYS);
  }
}

// join a remembered network straight from the Known networks page - no scan,
// no keyboard, works with WiFi fully down; a failed attempt returns there
static void knownJoin(int i) {
  if (i < 0 || i >= knownCount) return;
  joinBackScr = SCR_KNOWN;
  tryIdx = -1;
  beginConnect(known[i].ssid, known[i].pass);
}

static void menuActivate() {
  switch (menuSel) {
    case 0: goScreen(SCR_HUD); break;                          // resume
    case 1: goScreen(SCR_TLM); break;                          // telemetry submenu
    case 2: goScreen(SCR_PARAMS); break;                       // parameters page
    case 3: goScreen(SCR_CMDS); break;                         // commands page
    case 4: goScreen(SCR_MAP); break;                          // world map / GPS
    case 5: goScreen(SCR_SETTINGS); break;                     // settings submenu
    case 6: mshStarted = false; goScreen(SCR_MESH); break;     // Meshtastic tab (prompts)
  }
}

// ---- Settings submenu (LEDs + dark mode live here) ------------------------
static void settingsActivate() {
  switch (setSel) {
    case 0: goScreen(SCR_NET); break;                         // network submenu
    case 1: goScreen(SCR_LEDS); break;                        // LED control
    case 2:                                                   // brightness edit mode
      briPrev = briLevel; briEdit = true; drawSettings();
      break;
    case 3:                                                   // dark mode toggle
      gDark = !gDark;
      saveDark();
      tft.fillScreen(TFT_BLACK); drawStatus(true); drawSettings();  // repaint in theme
      break;
    case 4:                                                   // auto-dim toggle
      autoDim = !autoDim;
      saveAuto();
      if (!autoDim && dimmed) { dimmed = false; applyBrightness(); }
      drawSettings();
      break;
    case 5: goScreen(SCR_MSC); break;                         // MSC (SD over UART)
    case 6: goScreen(SCR_INFO); break;                        // system info
    case 7: goScreen(SCR_MENU); break;                        // back
  }
}

// ---- Network submenu actions ----------------------------------------------
static void netActivate() {
  switch (netMenuSel) {
    case 0: goScreen(SCR_WIFI); break;                         // Wi-Fi networks
    case 1: goScreen(SCR_KNOWN); break;                        // known networks
    case 2: goScreen(SCR_WIFI); break;                        // rescan (goScreen scans)
    case 3: forgetCreds(); drawNetMenu(); break;               // forget all (stay)
    case 4: goScreen(SCR_SETTINGS); break;                     // back (Network -> Settings)
  }
}

// ---- Commands page actions -------------------------------------------------
// MAVLink expects a GCS to REPEAT COMMAND_LONG with an incrementing
// `confirmation` field until the vehicle answers with COMMAND_ACK. Sending one
// frame and hoping is a coin flip on an ELRS link that delivers ~1 frame/s -
// and a lost frame is indistinguishable from "the page is broken", because the
// vehicle never sees the command and therefore never complains either. So every
// command goes through this tracker: resend on a timer, stop at the ACK, and
// give up after CMD_MAX_TRIES with an on-screen reason.
#define CMD_RETRY_MS   1200          // resend interval
#define CMD_MAX_TRIES  8             // ~10 s of trying before giving up
// Read-only probe: MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES. ArduPilot always
// answers it with COMMAND_ACK and it touches neither arm state nor flight mode,
// so no RC switch, mode-switch position or failsafe can suppress or veto it.
// That makes it the clean separator between the two failures that look alike:
//   * probe ACKed, ARM denied  -> the uplink is fine; the FC is refusing to arm
//     (RC arm switch, pre-arm checks, safety switch) - the operator's theory
//   * probe also un-ACKed      -> nothing reaches the FC at all (link/SYSID)
#define CMD_TEST_LINK  520
// why the last command didn't land (shown on screen, never guessed at)
#define CMD_ERR_NONE   0
#define CMD_ERR_NOLINK 1             // mavReady() false: nothing to send on
#define CMD_ERR_TX     2             // socket refused the frame
static struct {
  uint16_t id;                       // command in flight (0 = none)
  float    p[7];
  uint8_t  conf, tries;
  bool     active;                   // still retrying
  bool     acked;                    // vehicle answered
  bool     sent;                     // false = never left the GCS
  uint8_t  result;                   // MAV_RESULT from COMMAND_ACK
  uint8_t  err;                      // CMD_ERR_*
  uint16_t acksAtStart;              // tlm.ackCount when we sent
  uint32_t sentMs, doneMs, ackRef;   // ackRef = tlm.ackMs when we sent
} cmdTx = {};

// COMMAND_ACK result -> the words Mission Planner shows
static const char *mavResultName(uint8_t r) {
  switch (r) {
    case 0: return "ACCEPTED";
    case 1: return "TEMP-REJECTED";
    case 2: return "DENIED";
    case 3: return "UNSUPPORTED";
    case 4: return "FAILED";
    case 5: return "IN PROGRESS";
    case 6: return "CANCELLED";
    default: return "unknown";
  }
}

// queue a command and send the first copy
static void cmdSend(uint16_t cmd, float p1, float p2) {
  cmdTx.id = cmd; cmdTx.p[0] = p1; cmdTx.p[1] = p2;
  for (int i = 2; i < 7; i++) cmdTx.p[i] = 0;
  cmdTx.active = false; cmdTx.acked = false; cmdTx.result = 0;
  cmdTx.err = CMD_ERR_NONE; cmdTx.doneMs = millis();
  if (!mavReady()) {                 // no uplink: say so instead of going quiet
    cmdTx.sent = false; cmdTx.tries = 0; cmdTx.err = CMD_ERR_NOLINK;
    drawCmds();
    return;
  }
  cmdTx.sent = true; cmdTx.active = true; cmdTx.err = CMD_ERR_NONE;
  cmdTx.tries = 1; cmdTx.conf = 0; cmdTx.sentMs = millis();
  uint32_t failsBefore = mavTxFail;
  tlmLock(); cmdTx.ackRef = tlm.ackMs; cmdTx.acksAtStart = tlm.ackCount; tlmUnlock();
  mavCmdLongConf(cmd, cmdTx.p[0], cmdTx.p[1], 0, 0, 0, 0, 0, cmdTx.conf);
  if (mavTxFail != failsBefore) {    // the socket refused it: do not claim "sent"
    cmdTx.active = false; cmdTx.sent = false; cmdTx.err = CMD_ERR_TX;
    cmdTx.doneMs = millis();
  }
  drawCmds();                        // reflect the real outcome immediately
}

// called every loop(): resend until ACKed, then stop
static void cmdPump() {
  if (!cmdTx.active) return;
  uint32_t ackMs; uint16_t ackCmd; uint8_t ackRes;
  tlmLock(); ackMs = tlm.ackMs; ackCmd = tlm.ackCmd; ackRes = tlm.ackResult; tlmUnlock();
  const uint32_t now = millis();
  if (ackMs != cmdTx.ackRef && ackCmd == cmdTx.id) {   // answered
    if (ackRes == 5) {                                 // IN PROGRESS: more to come
      cmdTx.ackRef = ackMs;
      cmdTx.sentMs = now;                              // restart the retry timer
      if (scr == SCR_CMDS) drawCmds();
      return;
    }
    cmdTx.active = false; cmdTx.acked = true;
    cmdTx.result = ackRes; cmdTx.doneMs = now;
    if (scr == SCR_CMDS) drawCmds();
    return;
  }
  if (now - cmdTx.sentMs < CMD_RETRY_MS) return;
  if (cmdTx.tries >= CMD_MAX_TRIES) {                  // nobody home
    cmdTx.active = false; cmdTx.doneMs = now;
    if (scr == SCR_CMDS) drawCmds();
    return;
  }
  cmdTx.tries++; cmdTx.conf++; cmdTx.sentMs = now;
  uint32_t failsBefore = mavTxFail;
  mavCmdLongConf(cmdTx.id, cmdTx.p[0], cmdTx.p[1], 0, 0, 0, 0, 0, cmdTx.conf);
  if (mavTxFail != failsBefore) {          // socket refused it: stop, don't lie
    cmdTx.active = false; cmdTx.sent = false; cmdTx.err = CMD_ERR_TX;
    cmdTx.doneMs = now;
  }
  if (scr == SCR_CMDS) drawCmds();
}

static void cmdsActivate() {
  switch (cmdSel) {
    case 0: cmdSend(400, 1, 0); break;      // ARM    (MAV_CMD_COMPONENT_ARM_DISARM)
    case 1: cmdSend(400, 0, 0); break;      // DISARM
    case 2: cmdSend(20,  0, 0); break;      // RTL    (MAV_CMD_NAV_RETURN_TO_LAUNCH)
    case 3: cmdSend(CMD_TEST_LINK, 0, 0); break;  // read-only uplink probe
    case 4: goScreen(SCR_MENU); break;      // back
  }
}

// ---- Parameters page actions ------------------------------------------------
static void paramsEnter() {
  // request the current value of every param in the table (-> PARAM_VALUE)
  if (!mavReady()) return;
  for (int i = 0; i < NPARAMS; i++) mavRequestParam(PARAMS[i].id);
}

static void paramsActivate() {
  if (paramSel >= NPARAMS) { goScreen(SCR_PARAMS); return; }     // Back row -> submenu
  const ParamDef &p = PARAMS[paramSel];
  if (!paramEditing) {
    // enter edit mode, seeded from the cached vehicle value if we have one
    ParamSlot sl;
    int idx = paramCacheIdx(p.id);
    paramEditing = true;
    paramEditVal = (paramSlotAt(idx, sl)) ? sl.value : p.mn;
    if (paramEditVal < p.mn) paramEditVal = p.mn;
    if (paramEditVal > p.mx) paramEditVal = p.mx;
  } else {
    // commit: PARAM_SET with the type the vehicle reported, then re-read
    ParamSlot sl;
    int idx = paramCacheIdx(p.id);
    if (paramSlotAt(idx, sl)) mavSetParam(p.id, paramEditVal, sl.type);
    paramEditing = false;
    mavRequestParam(p.id);
  }
  drawParams();
}

// ==========================================================================
// keyboard (for entering a WiFi password with the encoder or touch)
// ==========================================================================
// 7 full rows of 10 + one function row of 4  =>  74 keys
static const char *KB_ROWS[7] = {
  "1234567890",
  "qwertyuiop",
  "asdfghjkl-",
  "zxcvbnm_.@",
  "QWERTYUIOP",
  "ASDFGHJKL:",
  "ZXCVBNM! ?",
};
static const char *KB_FN[4] = { "DEL", "SPC", "ESC", "OK" };
static constexpr int KB_FULLROWS = 7, KB_PERROW = 10;

// --- keyboard painting helpers ----------------------------------------------
// Every cell paints its OWN full background, so a delta repaint fully covers
// the old state - the screen never needs a body-wide clear, which is what made
// encoder moves strobe (74 colored cells blinking to black on every detent).
static int kbTop()  { return HEADER_H + 46; }
static int kbKh()   { return (SCREEN_H - kbTop() - 16) / (KB_FULLROWS + 1); }
static int kbKw()   { return SCREEN_W / KB_PERROW; }
static int kbFw()   { return SCREEN_W / 4; }
static int kbPainted = -1;                 // cursor cell last painted (-1 = full)

static void drawKeyCell(int idx) {
  if (idx < 0 || idx >= KB_FULLROWS * KB_PERROW + 4) return;
  int top = kbTop(), kh = kbKh();
  bool cur = (idx == kbCursor);
  if (idx < KB_FULLROWS * KB_PERROW) {
    int r = idx / KB_PERROW, c = idx % KB_PERROW;
    int x = c * kbKw(), y = top + r * kh;
    tft.fillRect(x + 1, y + 1, kbKw() - 2, kh - 2, cur ? COL_ACC : 0x18C3);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(cur ? TFT_BLACK : TFT_WHITE, cur ? COL_ACC : 0x18C3);
    char s[2] = { KB_ROWS[r][c], 0 };
    tft.drawString(s, x + kbKw() / 2, y + kh / 2, 2);
  } else {
    int f = idx - KB_FULLROWS * KB_PERROW;
    int x = f * kbFw(), y = top + KB_FULLROWS * kh;
    uint16_t bg = cur ? COL_ACC : (f == 3 ? COL_GOOD : 0x18C3);
    tft.fillRect(x + 1, y + 1, kbFw() - 2, kh - 2, bg);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(cur ? TFT_BLACK : TFT_WHITE, bg);
    tft.drawString(KB_FN[f], x + kbFw() / 2, y + kh / 2, 2);
  }
}

// the entry field clears ITS OWN box so shrinking text leaves no ghost chars
static void drawKbField() {
  tft.fillRect(4, HEADER_H + 20, SCREEN_W - 8, 20, TFT_BLACK);
  tft.drawRect(4, HEADER_H + 20, SCREEN_W - 8, 20, COL_LINE);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  String shown;
  if (kbTgt == KB_PARAM_SEARCH) shown = kbBuf;
  else { for (int i = 0; i < kbLen; i++) shown += '*'; }
  tft.drawString(shown + "_", 8, HEADER_H + 24, 2);
}

// encoder/touch fast path: repaint only the old + new cursor cell
static void kbSyncCursor() {
  if (kbPainted == kbCursor) return;
  if (kbPainted >= 0) drawKeyCell(kbPainted);
  drawKeyCell(kbCursor);
  kbPainted = kbCursor;
}

static void kbTypeAtCursor() {
  if (kbCursor < KB_FULLROWS * KB_PERROW) {
    int r = kbCursor / KB_PERROW, c = kbCursor % KB_PERROW;
    if (kbLen < 63) { kbBuf[kbLen++] = KB_ROWS[r][c]; kbBuf[kbLen] = 0; }
  } else {
    int fn = kbCursor - KB_FULLROWS * KB_PERROW;   // 0..3
    if (fn == 0) { if (kbLen > 0) { kbBuf[--kbLen] = 0; } }        // DEL
    else if (fn == 1) { if (kbLen < 63) { kbBuf[kbLen++] = ' '; kbBuf[kbLen] = 0; } } // SPC
    else if (fn == 2) {                                             // ESC
      goScreen(kbTgt == KB_PARAM_SEARCH ? SCR_PALL : SCR_WIFI); return;
    }
    else if (fn == 3) {                                             // OK
      if (kbTgt == KB_PARAM_SEARCH) {
        strncpy(pallFilter, kbBuf, sizeof(pallFilter) - 1);
        pallFilter[sizeof(pallFilter) - 1] = 0;
        goScreen(SCR_PALL);            // re-enter: re-applies the filter
        return;
      }
      saveCreds(kbTargetSsid, kbBuf);
      beginConnect(kbTargetSsid, kbBuf);
      return;
    }
  }
  kbSyncCursor();     // a tap may have jumped the cursor
  drawKbField();      // the text just changed (char / DEL / SPC)
}

// ==========================================================================
// drawing
// ==========================================================================
// small battery glyph for the header (GCS pack, reported by the Pico)
// battery level as a quantised 0-100; shared by the icon and the status-bar
// change gate so both always agree on when the level "changed"
static int battPct() {
  if (!gcsBattSeen) return 0;
  float p = (gcsBattV - BATT_EMPTY) / (BATT_FULL - BATT_EMPTY);
  if (p < 0.0f) p = 0.0f;
  if (p > 1.0f) p = 1.0f;
  return (int)(p * 100.0f + 0.5f);
}

static void drawBattIcon(int rightX, int cy) {
  const int w = 26, h = 14, nubW = 3;
  const int bodyW = w - nubW;
  const int bx = rightX - w;
  const int by = cy - h / 2;

  int pct = battPct();
  uint16_t fillC = pct >= 50 ? COL_GOOD : (pct >= 20 ? COL_ACC : COL_BAD);

  tft.drawRect(bx, by, bodyW, h, TFT_SILVER);            // body outline
  tft.fillRect(bx + bodyW, cy - 3, nubW, 6, TFT_SILVER); // + terminal
  if (gcsBattSeen && pct > 0) {                          // level fill
    int fw = ((bodyW - 4) * pct) / 100;
    if (fw > 0) tft.fillRect(bx + 2, by + 2, fw, h - 4, fillC);
  }
  // charging: overlay a lightning bolt (readable over any fill colour)
  if (gcsCharging) {
    int cx = bx + bodyW / 2;
    int bl = cx - 3, br = cx + 3, tp = cy - 5, bt = cy + 5, md = cy;
    tft.fillTriangle(br, tp, bl, md, br, md, TFT_WHITE);  // upper stroke
    tft.fillTriangle(bl, md, br, md, bl, bt, TFT_WHITE);  // lower stroke
  }
}

// bumped whenever the screen was cleared wholesale (drawStatus(force)), so
// every other cached region (hud rows, banner, hint, map footer) knows it
// must repaint at least once
static uint32_t uiGen = 1;

// premade 16x16 satellite glyph (XBM, LSB-first): two solar panels + spine,
// body, mast with dish, and two signal ticks - drawn with drawXBitmap so the
// header indicator is a proper icon instead of primitive shapes
static const uint8_t SAT_ICON16[32] = {
  0x90,0x0B,  // ..........#..#..   dish top + ticks
  0x08,0x11,  // ...#..#....#...   tick + mast + tick
  0x00,0x01,  // ........#.......   mast
  0x00,0x01,  // ........#.......   mast
  0x0E,0x71,  // ...###..#..###..   panel tops + mast
  0xCE,0x73,  // ###..####..####.   panels + body
  0xCE,0x73,  // ###..####..####.
  0xFE,0x7F,  // ###############.   spine
  0xFE,0x7F,  // ###############.
  0xCE,0x73,  // ###..####..####.
  0xCE,0x73,  // ###..####..####.
  0x0E,0x70,  // ...###....###...   panel bottoms
  0x00,0x00, 0x00,0x00, 0x00,0x00, 0x00,0x00
};

static void drawStatus(bool force) {
  bool wifiUp = (WiFi.status() == WL_CONNECTED);
  bool tlmUp  = (tlm.anyMs && (millis() - tlm.anyMs) < TLM_STALE_MS);
  bool link   = linkUp();
  bool fix    = gcsFix && (millis() - gcsFixMs) <= 3500;
  int  pct    = battPct();

  // geometry + the final (trimmed) ssid text are needed by the change gate too
  int satX = (SCREEN_W - 76) - tft.textWidth("TLM", 2) - 22;   // 16 px icon + 6 px gap
  int ssidMax = (satX - 6) - 86;
  String ssid;
  if (wifiUp) {
    ssid = WiFi.SSID();
    if (tft.textWidth(ssid, 1) > ssidMax) {
      while (ssid.length() > 1 && tft.textWidth(ssid + "..", 1) > ssidMax) ssid.remove(ssid.length() - 1);
      ssid += "..";
    }
  } else {
    ssid = wifiConnecting ? "connecting.." : "no wifi";
  }

  // ---- change gate ---------------------------------------------------------
  // The header is cleared and repainted as ONE block; at HUD frame rate that
  // used to be a visible 8 Hz blink of the whole bar. Cache every input and
  // return without touching the SPI bus when nothing changed.
  static uint32_t sGen = 0;
  static bool sLink = false, sTlm = false, sWifi = false, sFix = false, sChg = false;
  static int sPct = -1;
  static String sSsid;
  if (force) uiGen++;                           // screen was cleared underneath
  if (sGen == uiGen && link == sLink && tlmUp == sTlm && wifiUp == sWifi &&
      fix == sFix && gcsCharging == sChg && pct == sPct && ssid == sSsid) {
    return;                                     // nothing changed: no SPI at all
  }
  sGen = uiGen; sLink = link; sTlm = tlmUp; sWifi = wifiUp;
  sFix = fix; sChg = gcsCharging; sPct = pct; sSsid = ssid;

  tft.fillRect(0, 0, SCREEN_W, HEADER_H, TFT_DARKGREY);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_DARKGREY);
  tft.drawString("CYD GCS", 4, 4, 2);

  // pico link dot
  tft.fillCircle(78, 12, 3, link ? COL_GOOD : COL_MUTED);

  // GCS battery icon (far right)
  drawBattIcon(SCREEN_W - 4, HEADER_H / 2);

  // right side: wifi + telemetry (shifted left to clear the battery icon)
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(tlmUp ? COL_GOOD : TFT_SILVER, TFT_DARKGREY);
  tft.drawString(tlmUp ? "TLM" : "--", SCREEN_W - 76, 4, 2);
  tft.setTextColor(wifiUp ? COL_ACC : COL_BAD, TFT_DARKGREY);
  tft.drawString(wifiUp ? "WiFi" : "----", SCREEN_W - 36, 4, 2);

  // satellite fix indicator, immediately left of the TLM label (satX was
  // measured above so it can never collide with the font-2 text next to it).
  // Premade bitmap: blue = locked, red = dropped/stale
  uint16_t ic = fix ? TFT_BLUE : COL_BAD;
  tft.drawXBitmap(satX, 4, SAT_ICON16, 16, 16, ic);

  // connected ssid (already trimmed to fit above)
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(COL_SOFT, TFT_DARKGREY);
  tft.drawString(ssid, 86, 4, 1);
}

static void drawWifiList() {
  // no body clear: every row paints its own background; the title and the
  // "no networks" hint clear their own zones so transitions leave no ghosts
  tft.setTextDatum(TL_DATUM);
  tft.fillRect(0, HEADER_H + 2, 220, 18, TFT_BLACK);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString(scanning ? "Scanning.." : "Select WiFi", 4, HEADER_H + 2, 2);

  int listTop = HEADER_H + 20;
  int rows = (SCREEN_H - listTop - 14) / ROW_H;
  if (netCount == 0 && !scanning) {
    tft.fillRect(0, listTop, SCREEN_W, rows * ROW_H, TFT_BLACK);   // drop stale rows
    tft.setTextColor(COL_MUTED, TFT_BLACK);
    tft.drawString("No networks. Rescan in the Network menu.", 4, listTop + 4, 1);
  }
  // scroll window around selection
  if (netSel < netScroll) netScroll = netSel;
  if (netSel >= netScroll + rows) netScroll = netSel - rows + 1;

  for (int i = 0; i < rows; i++) {
    int idx = netScroll + i;
    if (idx >= netCount) break;
    int y = listTop + i * ROW_H;
    bool selRow = (idx == netSel);
    tft.fillRect(0, y, SCREEN_W, ROW_H, selRow ? COL_LINE : TFT_BLACK);
    // signal bars
    int bars = map(constrain(nets[idx].rssi, -90, -30), -90, -30, 1, 4);
    for (int b = 0; b < 4; b++) {
      int h = 3 + b * 3;
      uint16_t c = (b < bars) ? (selRow ? TFT_WHITE : COL_GOOD) : COL_DIM;
      tft.fillRect(4 + b * 4, y + ROW_H - 4 - h, 3, h, c);
    }
    // lock / open
    tft.setTextColor(nets[idx].open ? COL_GOOD : COL_ACC, selRow ? COL_LINE : TFT_BLACK);
    tft.drawString(nets[idx].open ? "[open]" : "[lock]", 24, y + 2, 1);
    // ssid
    tft.setTextColor(selRow ? TFT_WHITE : TFT_SILVER, selRow ? COL_LINE : TFT_BLACK);
    String s = nets[idx].ssid;
    if (s.length() > 18) s = s.substring(0, 18) + "..";
    tft.drawString(s, 24, y + 11, 1);
    // rssi + channel (right)
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(selRow ? TFT_WHITE : COL_SOFT, selRow ? COL_LINE : TFT_BLACK);
    tft.drawString(String(nets[idx].rssi) + " " + String(nets[idx].ch), SCREEN_W - 4, y + 2, 1);
    // remembered-network check mark (right, under the rssi text)
    if (knownIdx(nets[idx].ssid) >= 0) {
      uint16_t cc = selRow ? TFT_WHITE : COL_GOOD;
      int cx = SCREEN_W - 26, cy = y + 15;
      tft.drawLine(cx, cy, cx + 3, cy + 3, cc);
      tft.drawLine(cx + 3, cy + 3, cx + 9, cy - 3, cc);
    }
    tft.setTextDatum(TL_DATUM);
  }
  // hint
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:join  hold:back", 4, SCREEN_H - 2, 1);
}

// Known networks: the remembered list, fully usable with WiFi down (no scan).
static void drawKnown() {
  tft.setTextDatum(TL_DATUM);
  tft.fillRect(0, HEADER_H + 2, 220, 18, TFT_BLACK);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Known networks", 4, HEADER_H + 2, 2);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString(String(knownCount) + "/" + String(MAX_KNOWN), SCREEN_W - 4, HEADER_H + 4, 1);
  tft.setTextDatum(TL_DATUM);

  int listTop = HEADER_H + 20;
  int rows = (SCREEN_H - listTop - 14) / ROW_H;
  bool conn = (WiFi.status() == WL_CONNECTED);
  String cur = conn ? WiFi.SSID() : String("");
  if (knownCount == 0) {
    tft.setTextColor(COL_MUTED, TFT_BLACK);
    tft.drawString("No known networks yet.", 4, listTop + 4, 1);
    tft.drawString("Join one from Wi-Fi networks", 4, listTop + 16, 1);
    tft.drawString("in the Network menu.", 4, listTop + 28, 1);
  }
  if (knownSel >= knownCount) knownSel = knownCount ? knownCount - 1 : 0;
  if (knownSel < 0) knownSel = 0;
  for (int i = 0; i < rows && i < knownCount; i++) {
    int y = listTop + i * ROW_H;
    bool sel = (i == knownSel);
    tft.fillRect(0, y, SCREEN_W, ROW_H, sel ? COL_LINE : TFT_BLACK);
    tft.setTextColor(known[i].pass[0] ? COL_ACC : COL_GOOD, sel ? COL_LINE : TFT_BLACK);
    tft.drawString(known[i].pass[0] ? "[lock]" : "[open]", 4, y + 2, 1);
    tft.setTextColor(sel ? TFT_WHITE : TFT_SILVER, sel ? COL_LINE : TFT_BLACK);
    tft.drawString(known[i].ssid, 4, y + 11, 1);
    if (conn && cur == known[i].ssid) {
      tft.setTextDatum(TR_DATUM);
      tft.setTextColor(COL_GOOD, sel ? COL_LINE : TFT_BLACK);
      tft.drawString("connected", SCREEN_W - 4, y + 2, 1);
      tft.setTextDatum(TL_DATUM);
    }
  }
  // joining indicator: this page stays visible while the attempt runs
  if (wifiConnecting) {
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(COL_ACC, TFT_BLACK);
    tft.drawString("joining..", SCREEN_W - 4, listTop + rows * ROW_H + 4, 1);
    tft.setTextDatum(TL_DATUM);
  }
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:join  hold:back", 4, SCREEN_H - 2, 1);
  tft.setTextDatum(TL_DATUM);
}
static void drawKeys() {   // full paint - entry only (goScreen cleared the screen)
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  String title;
  if (kbTgt == KB_PARAM_SEARCH) title = "Search params";
  else { title = "Pass: "; title += kbTargetSsid; }
  if (title.length() > 30) title = title.substring(0, 30) + "..";
  tft.drawString(title, 4, HEADER_H + 2, 2);

  drawKbField();
  for (int i = 0; i < KB_FULLROWS * KB_PERROW + 4; i++) drawKeyCell(i);

  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:type  hold:back", 4, SCREEN_H - 2, 1);
  kbPainted = kbCursor;
}

static void drawMenu() {
  // no body clear: every row paints its own background, so redraws (entry,
  // encoder moves, theme change) overwrite the old pixels instead of
  // strobing the whole screen to black first
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Menu", 4, HEADER_H + 2, 2);
  // 7 rows at a 22 px pitch (Network + Info live under Settings now)
  const char *items[7] = { "Resume HUD", "Telemetry  >", "Parameters  >",
                           "Commands  >", "Map  >", "Settings  >", "Meshtastic  >" };
  int top = HEADER_H + 26;
  int y = top;
  for (int i = 0; i < 7; i++) {
    bool cur = (i == menuSel);
    tft.fillRect(2, y, SCREEN_W - 4, 20, cur ? COL_LINE : TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(cur ? TFT_WHITE : TFT_SILVER, cur ? COL_LINE : TFT_BLACK);
    tft.drawString(items[i], 10, y + 2, 2);
    y += 22;
  }
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:select  hold:back", 4, SCREEN_H - 2, 1);
}

// ---- Settings submenu: LED control + theme --------------------------------
static void drawSettings() {
  tft.setTextDatum(TL_DATUM);
  tft.fillRect(0, HEADER_H + 2, 220, 18, TFT_BLACK);   // title strip clears on theme switch
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Settings", 4, HEADER_H + 2, 2);
  String lbl[8];
  lbl[0] = "Network  >";
  lbl[1] = "LEDs  >";
  lbl[2] = briEdit ? (String("Brightness: ") + briLevel + "%  adjust")
                   : (String("Brightness: ") + briLevel + "%");
  lbl[3] = String("Dark mode: ") + (gDark ? "ON" : "OFF");
  lbl[4] = String("Auto-dim (2 min): ") + (autoDim ? "ON" : "OFF");
  lbl[5] = "MSC mode";
  lbl[6] = "Info";
  lbl[7] = "Back";
  int top = HEADER_H + 22, y = top;
  for (int i = 0; i < 8; i++) {
    bool cur = (i == setSel);
    tft.fillRect(2, y, SCREEN_W - 4, 20, cur ? COL_LINE : TFT_BLACK);
    tft.setTextColor(cur ? TFT_WHITE : (i == 7 ? COL_MUTED : TFT_SILVER), cur ? COL_LINE : TFT_BLACK);
    if (i == 2 && briEdit) tft.setTextColor(cur ? TFT_BLACK : COL_ACC, cur ? COL_ACC : TFT_BLACK);
    tft.drawString(lbl[i], 10, y + 2, 2);
    y += 22;
  }
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString(briEdit ? "rot:adjust  click:save  hold:cancel"
                         : "rot:move  click:select  hold:back", 4, SCREEN_H - 2, 1);
  tft.setTextDatum(TL_DATUM);
}

// ---- Info page: hardware / firmware identification (drawn on entry) -------
static void drawInfo() {
  tft.setTextDatum(TL_DATUM);
  tft.fillRect(0, HEADER_H + 2, 220, 18, TFT_BLACK);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Info", 4, HEADER_H + 2, 2);

  String wifi = (WiFi.status() == WL_CONNECTED)
                  ? WiFi.SSID() + " " + WiFi.localIP().toString()
                  : String("not connected");
  String bat = gcsBattSeen
                 ? (String(gcsBattV, 2) + " V  " + String(battPct()) + "%  1S" +
                    (gcsCharging ? String("  charging") : String("")))
                 : String("no data");
  String link = linkUp() ? String("up") : String("down");
  uint32_t up = millis() / 1000;
  String uptime = String(up / 3600) + "h " + String((up / 60) % 60) + "m " +
                  String(up % 60) + "s";
  String app = String(ESP.getSketchSize() / 1024) + " KB (" +
               String((uint32_t)((ESP.getSketchSize() * 100ULL) / 1310720ULL)) + "%)";

  const int x0 = 6, x1 = 116;
  int y = HEADER_H + 24;
  auto row = [&](const String &k, const String &v) {
    tft.setTextColor(COL_MUTED, TFT_BLACK);
    tft.drawString(k, x0, y, 1);
    tft.setTextColor(TFT_SILVER, TFT_BLACK);
    tft.drawString(v, x1, y, 1);
    y += 13;
  };
  row("Firmware",    String("mavcyd " FW_VER "  " __DATE__));
  row("Board",       "2432S028R (CYD) 320x240");
  row("MCU",         String(ESP.getChipModel()) + " rev" + String(ESP.getChipRevision()));
  row("CPU",         String(ESP.getCpuFreqMHz()) + " MHz, dual core");
  row("Flash",       String(ESP.getFlashChipSize() / 1048576) + " MB @ " +
                     String(ESP.getFlashChipSpeed() / 1000000) + " MHz");
  row("Arduino",     ESP.getCoreVersion());
  row("App",         app);
  row("Free heap",   String(ESP.getFreeHeap() / 1024) + " KB");
  row("Coprocessor", "RP2040 (Pico) @115200");
  row("Link",        link + (gcsFix ? String(", GPS ") + String(gcsSats) + "sat"
                                     : String(", GPS no fix")));
  row("GPS",         "u-blox M6 Neo, UART 9600");
  row("GCS battery", bat);
  row("WiFi",        wifi);
  row("Uptime",      uptime);

  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:-  hold:back", 4, SCREEN_H - 2, 1);
  tft.setTextDatum(TL_DATUM);
}

// ---- MSC mode: SD card exposed to the PC over UART0 ------------------------
static void drawMsc() {
  tft.setTextDatum(TL_DATUM);
  tft.fillRect(0, HEADER_H + 2, 260, 18, TFT_BLACK);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("MSC mode - SD over UART", 4, HEADER_H + 2, 2);
  // why the last boot happened - shows brownout vs watchdog vs software reset
  // after a crash (the ROM boot banner prints at 115200, above this port's baud)
  const char *rr = "other";
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: rr = "power-on"; break;
    case ESP_RST_EXT:     rr = "external"; break;
    case ESP_RST_SW:      rr = "software"; break;
    case ESP_RST_PANIC:   rr = "PANIC"; break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:     rr = "WATCHDOG"; break;
    case ESP_RST_DEEPSLEEP: rr = "deep sleep"; break;
    case ESP_RST_BROWNOUT:  rr = "BROWNOUT (supply!)"; break;
    default: break;
  }
  int y = HEADER_H + 28;
  auto line = [&](const String &t, uint16_t c) {
    tft.setTextColor(c, TFT_BLACK);
    tft.drawString(t, 6, y, 1);
    y += 14;
  };
  line("microSD shared with a computer at 921600 baud", TFT_SILVER);
  line("wiring:  ESP TX (GPIO1) -> adapter RX", COL_MUTED);
  line("         ESP RX (GPIO0) <- adapter TX", COL_MUTED);
  line("         GND           -> GND", COL_MUTED);
  y += 6;
  line(mscSdOk ? "SD card: mounted" : "SD card: NOT FOUND", mscSdOk ? COL_GOOD : COL_BAD);
  line(String("last boot: ") + rr, COL_ACC);
  line("run msc_gui.py on the computer", TFT_SILVER);
  y += 6;
  line("debug console shares this port (921600 now)", COL_MUTED);
  line("encoder + touch stay active", COL_MUTED);
  line("long-press to exit back to Settings", COL_MUTED);
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("hold:exit", 4, SCREEN_H - 2, 1);
  tft.setTextDatum(TL_DATUM);
}

// ---------------- Network submenu ------------------------------------------
static void drawNetMenu() {
  tft.setTextDatum(TL_DATUM);               // no body clear (rows self-paint)
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Network", 4, HEADER_H + 2, 2);
  const char *items[5] = { "Wi-Fi networks", "Known networks", "Rescan WiFi", "Forget all networks", "Back" };
  int top = HEADER_H + 26, y = top;
  for (int i = 0; i < 5; i++) {
    bool cur = (i == netMenuSel);
    tft.fillRect(2, y, SCREEN_W - 4, 26, cur ? COL_LINE : TFT_BLACK);
    tft.setTextColor(cur ? TFT_WHITE : (i == 4 ? COL_MUTED : TFT_SILVER), cur ? COL_LINE : TFT_BLACK);
    tft.drawString(items[i], 10, y + 5, 2);
    y += 28;
  }
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:select  hold:back", 4, SCREEN_H - 2, 1);
}

// ---------------- Telemetry submenu ------------------------------------------
// Protocol, transport (UDP / UDP+IP / TCP), port and host IP, all persisted.
static void drawTlmMenu() {
  tft.setTextDatum(TL_DATUM);               // no body clear (rows self-paint)
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Telemetry", 4, HEADER_H + 2, 2);
  int top = HEADER_H + 26, y = top;
  for (int i = 0; i < 5; i++) {
    bool cur = (i == tlmSel);
    tft.fillRect(2, y, SCREEN_W - 4, 26, cur ? COL_LINE : TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    if (i == 0 || i == 1) {
      // protocol (CRSF/MSP/MAVLink) and transport (UDP/UDP+IP/TCP) both cycle
      tft.setTextColor(cur ? TFT_WHITE : TFT_SILVER, cur ? COL_LINE : TFT_BLACK);
      tft.drawString(i == 0 ? String("Protocol: ") + tlmSourceName(tlmSource)
                            : String("Transport: ") + tlmTransportName(tlmTransport),
                     10, y + 5, 2);
      tft.setTextDatum(TR_DATUM);
      tft.setTextColor(cur ? COL_ACC : COL_MUTED, cur ? COL_LINE : TFT_BLACK);
      tft.drawString("tap>next", SCREEN_W - 6, y + 8, 1);
    } else if (i == 2) {
      tft.setTextColor(cur ? TFT_WHITE : TFT_SILVER, cur ? COL_LINE : TFT_BLACK);
      tft.drawString("Port: " + String(tlmPort), 10, y + 5, 2);
    } else if (i == 3) {
      // host IP: only used by UDP+IP (source filter) and TCP (connect target)
      bool used = (tlmTransport != TLM_UDP);
      tft.setTextColor(cur ? TFT_WHITE : (used ? TFT_SILVER : COL_DIM), cur ? COL_LINE : TFT_BLACK);
      tft.drawString("Host: " + tlmHost.toString(), 10, y + 5, 2);
    } else {
      tft.setTextColor(cur ? TFT_WHITE : COL_MUTED, cur ? COL_LINE : TFT_BLACK);
      tft.drawString("Back", 10, y + 5, 2);
    }
    y += 28;
  }
  // live status footer (loop() repaints just this strip when the text changes)
  tft.fillRect(0, SCREEN_H - 16, SCREEN_W, 16, TFT_BLACK);
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString(tlmStatusStr(), 4, SCREEN_H - 2, 1);
  tft.setTextDatum(TL_DATUM);
}

static void tlmActivate() {
  switch (tlmSel) {
    case 0: cycleTlmSource(); break;                 // protocol (cycles, saved)
    case 1: tlmApplyTransport(); break;              // transport (cycles, saved)
    case 2:                                          // port -> numeric keypad
      numTarget = NUM_TLM_PORT;
      snprintf(numBuf, sizeof(numBuf), "%u", tlmPort);
      numLen = strlen(numBuf); numCursor = 0;
      goScreen(SCR_NUM); return;
    case 3:                                          // host IP -> numeric keypad
      numTarget = NUM_TLM_HOST;
      strncpy(numBuf, tlmHost.toString().c_str(), sizeof(numBuf) - 1);
      numBuf[sizeof(numBuf) - 1] = 0;
      numLen = strlen(numBuf); numCursor = 0;
      goScreen(SCR_NUM); return;
    case 4: goScreen(SCR_MENU); return;
  }
  drawTlmMenu();
}

// ---------------- LED submenu ------------------------------------------------
// Drives the Pico's LEDs via pico_fw.py handle_cmd(): led1 = red, led2 = green.
// The CYD tracks the state itself and re-syncs it whenever the link reappears
// (the Pico boots with both LEDs off after its self-test).
static void ledSet(int n, bool on) {
  ledOn[n - 1] = on;
  Serial1.printf("led%d:%s\n", n, on ? "on" : "off");
  if (scr == SCR_LEDS) drawLeds();
}

static void drawLeds() {
  tft.setTextDatum(TL_DATUM);               // no body clear (rows self-paint)
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("LEDs", 4, HEADER_H + 2, 2);
  const char *lab[3] = { "Red LED", "Green LED", "Back" };
  int top = HEADER_H + 26, y = top;
  for (int i = 0; i < 3; i++) {
    bool cur = (i == ledSel);
    tft.fillRect(2, y, SCREEN_W - 4, 26, cur ? COL_LINE : TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    if (i < 2) {
      uint16_t dot = (i == 0) ? TFT_RED : TFT_GREEN;   // swatch = physical colour
      if (ledOn[i]) tft.fillCircle(14, y + 13, 5, dot);
      else          tft.drawCircle(14, y + 13, 5, dot);
      tft.setTextColor(cur ? TFT_WHITE : TFT_SILVER, cur ? COL_LINE : TFT_BLACK);
      tft.drawString(String(lab[i]) + ": " + (ledOn[i] ? "ON" : "OFF"), 26, y + 5, 2);
    } else {
      tft.setTextColor(cur ? TFT_WHITE : COL_MUTED, cur ? COL_LINE : TFT_BLACK);
      tft.drawString("Back", 10, y + 5, 2);
    }
    y += 28;
  }
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:toggle  hold:back", 4, SCREEN_H - 2, 1);
}

static void ledActivate() {
  switch (ledSel) {
    case 0: ledSet(1, !ledOn[0]); break;
    case 1: ledSet(2, !ledOn[1]); break;
    case 2: goScreen(SCR_MENU); break;
  }
}

// strict dotted-quad parser (exactly 4 octets, 0..255, no empty groups)
static bool parseIpStr(const char *s, IPAddress &out) {
  int o[4], i = 0;
  const char *p = s;
  while (i < 4) {
    if (*p < '0' || *p > '9') return false;
    long v = 0; int digits = 0;
    while (*p >= '0' && *p <= '9') {
      v = v * 10 + (*p - '0');
      if (v > 255 || ++digits > 3) return false;
      p++;
    }
    o[i++] = (int)v;
    if (i < 4) { if (*p != '.') return false; p++; }
  }
  if (*p != 0) return false;
  out = IPAddress(o[0], o[1], o[2], o[3]);
  return true;
}

// --- numeric keypad painting (same delta rules as the keyboard) --------------
static int numTop() { return HEADER_H + 48; }
static int numKh()  { return (SCREEN_H - numTop() - 18) / 4; }
static int numKw()  { return SCREEN_W / 4; }
static int numPainted = -1;                // cursor cell last painted (-1 = full)

static void drawNumCell(int k) {
  static const char *lab[15] = { "1", "2", "3", ".", "4", "5", "6", "DEL",
                                 "7", "8", "9", "OK", "0", "CLR", "ESC" };
  if (k < 0 || k > 14) return;
  int top = numTop(), kh = numKh(), kw = numKw();
  if (k == 11) {                           // tall OK key (r2c3 into r3c3)
    int x = 3 * kw, y = top + 2 * kh;
    bool cur = (numCursor == 11);
    uint16_t bg = cur ? COL_ACC : COL_GOOD;
    tft.fillRect(x + 1, y + 1, kw - 2, 2 * kh - 2, bg);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(cur ? TFT_BLACK : TFT_WHITE, bg);
    tft.drawString("OK", x + kw / 2, y + kh, 2);
    return;
  }
  int r = k / 4, c = k % 4;
  int x = c * kw, y = top + r * kh;
  bool cur = (numCursor == k);
  bool dis = (k == 3 && numTarget != NUM_TLM_HOST);   // '.' useless for ports
  uint16_t bg = cur ? COL_ACC : (dis ? COL_DIM : 0x18C3);
  tft.fillRect(x + 1, y + 1, kw - 2, kh - 2, bg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(cur ? TFT_BLACK : (dis ? TFT_SILVER : TFT_WHITE), bg);
  tft.drawString(lab[k], x + kw / 2, y + kh / 2, 2);
}

// the entry field clears ITS OWN box so shrinking text leaves no ghosts
static void drawNumField() {
  tft.fillRect(4, HEADER_H + 20, SCREEN_W - 8, 22, TFT_BLACK);
  tft.drawRect(4, HEADER_H + 20, SCREEN_W - 8, 22, COL_LINE);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString(String(numBuf) + "_", 10, HEADER_H + 24, 2);
}

static void numSyncCursor() {
  if (numPainted == numCursor) return;
  if (numPainted >= 0) drawNumCell(numPainted);
  drawNumCell(numCursor);
  numPainted = numCursor;
}

// grid indices (must match lab[] in drawNumCell): 0..2='1'..'3', 3='.',
// 4..6='4'..'6', 7=DEL, 8..10='7'..'9', 11=OK (tall), 12='0', 13=CLR, 14=ESC
static void numAppend(int d) {                   // digit 0..9, capped at 15
  if (numLen < 15) { numBuf[numLen++] = (char)('0' + d); numBuf[numLen] = 0; }
}
static void numKeyAt(int k) {
  if (k >= 0 && k <= 2) {                        // '1' '2' '3'
    numAppend(k + 1);
  } else if (k >= 4 && k <= 6) {                 // '4' '5' '6'
    numAppend(k);
  } else if (k >= 8 && k <= 10) {                // '7' '8' '9'
    numAppend(k - 1);
  } else if (k == 3) {                          // '.' (host only)
    if (numTarget == NUM_TLM_HOST && numLen < 15) { numBuf[numLen++] = '.'; numBuf[numLen] = 0; }
  } else if (k == 7) {                          // DEL
    if (numLen > 0) { numBuf[--numLen] = 0; }
  } else if (k == 11) {                         // OK: validate + commit
    if (numTarget == NUM_TLM_PORT) {
      long v = numLen ? atol(numBuf) : 0;
      if (v >= 1 && v <= 65535) { tlmSetPort((uint16_t)v); goScreen(SCR_TLM); return; }
    } else {
      IPAddress a;
      if (parseIpStr(numBuf, a)) { tlmSetHost(a); goScreen(SCR_TLM); return; }
    }
  } else if (k == 12) {                         // '0'
    numAppend(0);
  } else if (k == 13) {                         // CLR
    numLen = 0; numBuf[0] = 0;
  } else if (k == 14) {                         // ESC
    goScreen(SCR_TLM); return;
  }
  numSyncCursor();      // a tap may have jumped the cursor
  drawNumField();       // the entry text just changed
}

// ---------------- numeric keypad renderer ------------------------------------
static void drawNumPad() {   // full paint - entry only (goScreen cleared)
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString(numTarget == NUM_TLM_PORT ? "Telemetry port" : "Telemetry host IP",
                 4, HEADER_H + 2, 2);
  drawNumField();
  for (int k = 0; k < 15; k++) drawNumCell(k);   // includes the tall OK (11)
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:press  hold:back", 4, SCREEN_H - 2, 1);
  tft.setTextDatum(TL_DATUM);
  numPainted = numCursor;
}

// ---------------- Parameters ------------------------------------------------
static void drawParams() {
  // no body clear: rows paint their own bg; the two changing texts (uplink
  // flag, footer hint) clear their own strips - so value adjustments (which
  // redraw every detent) never strobe either
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Basic tuning", 4, HEADER_H + 2, 2);
  // uplink indicator (right of the title)
  tft.fillRect(SCREEN_W - 90, HEADER_H + 2, 86, 16, TFT_BLACK);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(mavReady() ? COL_GOOD : COL_MUTED, TFT_BLACK);
  tft.drawString(mavReady() ? "uplink ok" : "no uplink", SCREEN_W - 4, HEADER_H + 6, 1);
  int top = HEADER_H + 26, y = top;
  for (int i = 0; i <= NPARAMS; i++) {
    bool cur = (i == paramSel);
    bool isBack = (i == NPARAMS);
    tft.fillRect(2, y, SCREEN_W - 4, 26, cur ? COL_LINE : TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(cur ? TFT_WHITE : (isBack ? COL_MUTED : TFT_SILVER), cur ? COL_LINE : TFT_BLACK);
    if (isBack) {
      tft.drawString("Back", 10, y + 5, 2);
    } else {
      const ParamDef &p = PARAMS[i];
      ParamSlot sl;
      bool have = paramSlotAt(paramCacheIdx(p.id), sl);
      String right;
      if (cur && paramEditing) right = String(paramEditVal, p.dec) + String(p.unit);
      else if (have)           right = String(sl.value, p.dec) + String(p.unit);
      else                     right = "--";
      tft.drawString(p.label, 10, y + 5, 2);
      tft.setTextDatum(TR_DATUM);
      tft.setTextColor((cur && paramEditing) ? COL_ACC : (cur ? TFT_WHITE : COL_MUTED),
                       cur ? COL_LINE : TFT_BLACK);
      tft.drawString(right, SCREEN_W - 6, y + 5, 2);
    }
    y += 28;
  }
  tft.fillRect(0, SCREEN_H - 16, SCREEN_W, 16, TFT_BLACK);
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(paramEditing ? COL_ACC : COL_MUTED, TFT_BLACK);
  tft.drawString(paramEditing ? "rot:adjust  click:save  hold:cancel"
                              : "rot:move  click:edit  hold:back", 4, SCREEN_H - 2, 1);
}

// ---------------- Parameters submenu -----------------------------------------
static void drawParamsMenu() {
  tft.setTextDatum(TL_DATUM);               // no body clear (rows self-paint)
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Parameters", 4, HEADER_H + 2, 2);
  const char *items[3] = { "Basic tuning  >", "Full parameter list  >", "Back" };
  int top = HEADER_H + 26, y = top;
  for (int i = 0; i < 3; i++) {
    bool cur = (i == pmSel);
    tft.fillRect(2, y, SCREEN_W - 4, 26, cur ? COL_LINE : TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(cur ? TFT_WHITE : (i == 2 ? COL_MUTED : TFT_SILVER), cur ? COL_LINE : TFT_BLACK);
    tft.drawString(items[i], 10, y + 5, 2);
    y += 28;
  }
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:select  hold:back", 4, SCREEN_H - 2, 1);
}

static void pmenuActivate() {
  switch (pmSel) {
    case 0: goScreen(SCR_PTUNE); break;              // curated basic-tuning table
    case 1: goScreen(SCR_PALL); break;               // full list + search
    case 2: goScreen(SCR_MENU); break;
  }
}

// ---------------- full parameter list: download engine -----------------------
// Empirically established on this rig (ELRS 500 Hz / 1:2 via a TX backpack):
//
//  * PARAM_REQUEST_LIST does NOT produce a stream here - one request returns a
//    couple of PARAM_VALUE frames and then silence, so a passive receiver can
//    never fill a 1000-entry table.
//  * PARAM_REQUEST_READ *by index* is answered reliably (that is how the earlier
//    probe collected 80 parameters).
//  * The UPLINK is the bottleneck: blasting 20 requests/s overflowed the
//    backpack and ~96% were lost, so the replies (downlink) collapsed with them.
//
// So the table is walked by index. Two details make that work on this link:
// the request frame is sent as the 16-byte truncated form (MAVLink2 may drop
// trailing zeros), and requests are ACK-CLOCKED with an AIMD gap that widens
// whenever a request goes unanswered - so the walk automatically settles at
// whatever rate this particular radio actually carries instead of at a rate
// guessed in advance.
#define PW_SLOTS        2       // requests in flight
#define PW_PACE_START   300     // ms between requests at startup
#define PW_PACE_MIN      70     // fastest the walk will ever go
#define PW_PACE_MAX    1500     // slowest (first tries are deliberately easy)
#define PW_TIMEOUT_MS  4000     // an index is re-asked after this
#define PW_RETRIES        3
#define PW_RAMP_MS     1500     // adapt every 1.5 s

static uint16_t pwIdx[PW_SLOTS];
static uint32_t pwMs[PW_SLOTS];
static uint8_t  pwTry[PW_SLOTS];      // 0xFF = slot free
static uint32_t pwPaceMs   = PW_PACE_START;   // current adaptive pace
static uint32_t pwLastReq  = 0;               // last request put on the link
static uint32_t pwGot = 0;             // replies stored this window
static uint32_t pwTimeouts = 0;        // requests that needed a retry
static uint32_t pwTickMs   = 0;
static uint32_t paramTxCt  = 0;               // uplink frames (diagnostics)
static float    paramPps   = 0.0f;            // replies/second (diagnostics)
static uint32_t pwLastProgressMs = 0;         // stall watchdog

// End-of-table detection for a vehicle that will not tell us its size: after
// every reachable index is answered, the walk probes PW_END_RUN indices past
// the highest one seen. Silence from all of them means the table ended there.
#define PW_END_RUN   6         // consecutive silent probes past the frontier == end
#define PW_STALL_MS  25000     // no new index for this long -> jammed, restart

// Indices we have given up on, so the gap scan stops re-picking them. A plain
// ring of recent failures is enough: an index that answers later is simply
// marked normal, and the ring ages out on its own.
#define PW_RING      16
static uint16_t pwRing[PW_RING];
static uint8_t  pwRingN = 0, pwRingPos = 0;

static bool pwRingHas(uint16_t i) {
  for (int k = 0; k < pwRingN; k++) if (pwRing[k] == i) return true;
  return false;
}
static void pwRingAdd(uint16_t i) {
  if (pwRingHas(i)) return;
  pwRing[pwRingPos] = i;
  pwRingPos = (uint8_t)((pwRingPos + 1) % PW_RING);
  if (pwRingN < PW_RING) pwRingN++;
}
static void pwRingClrAll() { pwRingN = 0; pwRingPos = 0; }

// The walk works upward from this index: everything below it is answered, so
// the gap scan can start there instead of rescanning the whole table.
static uint16_t pwBaseIdx = 0;
// consecutive given-up (never answered) probes past the frontier
static int      pwDeadRun = 0;
// paramNewIdxMs snapshot used to detect "a new index arrived" (progress)
static uint32_t pwSeenProgressMs = 0;

// how many indices the vehicle has answered (map popcount)
static int paramSeenCount() {
  int n = 0;
  for (int i = 0; i < (int)sizeof(paramSeen); i++) {
    uint8_t v = paramSeen[i];
    while (v) { n += v & 1; v >>= 1; }
  }
  return n;
}

// first index below `want` we still have no answer for, -1 when complete
static int paramFirstGap(int want) {
  if (want <= 0 || want > TLM_PARAM_MAX) want = TLM_PARAM_MAX;
  for (int i = 0; i < want; i++) if (!paramHave(i)) return i;
  return -1;
}

static inline void pwClear() {
  for (int i = 0; i < PW_SLOTS; i++) pwTry[i] = 0xFF;
}

// Called every loop() while the full-list page is open.
static void paramPump() {
  if (!mavReady()) return;
  uint16_t want;
  // work to the GROWN size, never the raw reported count (see paramWant)
  tlmLock(); want = paramWant; tlmUnlock();
  const uint32_t now = millis();

  // --- link pacing (AIMD) --------------------------------------------------
  // Requests are ACK-CLOCKED: a new one goes out only when a slot frees, i.e.
  // when a reply actually arrived, so the natural rate is the vehicle's own
  // answer rate and the downlink cannot be overrun. The minimum gap only sets
  // the CEILING, and it learns what this radio can carry:
  //   * a timeout means a request got no answer at all -> the uplink lost a
  //     frame -> widen the gap multiplicatively
  //   * a window with no timeouts means there is headroom -> narrow it slightly
  // A controller that instead chased the measured reply rate runs away, because
  // a slower pace produces fewer replies which "justify" an even slower pace.
  if (now - pwTickMs >= PW_RAMP_MS) {
    if (pwTickMs) {
      paramPps = (float)pwGot * 1000.0f / (float)(now - pwTickMs);
      if (pwTimeouts) {                        // the link dropped our frames
        pwPaceMs = (pwPaceMs * 3) / 2;
      } else if (pwGot >= 4) {                 // clean window: probe faster
        pwPaceMs = (pwPaceMs * 95) / 100;
      }
      if (pwPaceMs < PW_PACE_MIN) pwPaceMs = PW_PACE_MIN;
      if (pwPaceMs > PW_PACE_MAX) pwPaceMs = PW_PACE_MAX;
    }
    pwTickMs = now; pwGot = 0; pwTimeouts = 0;
  }

  // --- frontier and end-of-table ------------------------------------------
  // The FC's param_count is only a HINT. Ending the walk when "every index
  // below the count is marked" is what produced the permanent "13 params"
  // stall: one under-reported count ended the download and nothing could raise
  // it again. Instead the frontier is pushed past every index that is answered
  // or abandoned, and the table is only declared finished after PW_END_RUN
  // consecutive probes beyond it came back unanswered.
  if (paramNewIdxMs != pwSeenProgressMs) {   // something new arrived: progress
    pwSeenProgressMs = paramNewIdxMs;
    pwDeadRun = 0;
  }
  while (pwBaseIdx < TLM_PARAM_MAX - 1 &&
         (paramHave(pwBaseIdx) || pwRingHas(pwBaseIdx)))
    pwBaseIdx++;
  if (pwDeadRun >= PW_END_RUN) { pwClear(); return; }   // really complete

  // --- stall watchdog ----------------------------------------------------
  // Nothing new for PW_STALL_MS while the table is incomplete: the front of the
  // queue is jammed on indices that will never answer. Drop the skip ring, let
  // the pacing recover, and start a fresh discovery pass immediately.
  if (now - paramNewIdxMs > PW_STALL_MS && now - pwLastProgressMs > PW_STALL_MS) {
    pwLastProgressMs = now;
    pwRingClrAll();
    pwPaceMs = PW_PACE_START;
    pwClear();
    pwBaseIdx = (want > pwBaseIdx) ? want : pwBaseIdx;   // re-scan from the frontier
    pwDeadRun = 0;
  }

  // --- discovery ---------------------------------------------------------
  // While the size is unknown, a list request every 8 s is the cheap way to
  // learn it (and it covers FCs that DO stream). The old code then hammered
  // index 0 forever waiting for a param_count that may never come; now the
  // normal walk below handles it, probing upward from the frontier instead.
  if (want == 0) {
    static uint32_t listMs = 0;
    if (listMs == 0 || now - listMs > 8000) {
      listMs = now;
      paramTxCt++;
      mavRequestParamList();
      return;                       // give the burst a chance before walking
    }
  }

  // --- retire answered / timed-out requests ------------------------------
  for (int i = 0; i < PW_SLOTS; i++) {
    if (pwTry[i] == 0xFF) continue;
    if (paramHave(pwIdx[i])) { pwTry[i] = 0xFF; pwGot++; continue; }
    if (now - pwMs[i] <= PW_TIMEOUT_MS) continue;
    if (pwTry[i] < PW_RETRIES) {
      pwTry[i]++;
      pwMs[i] = now;
      pwTimeouts++;                 // no answer in time: the link lost it
      paramTxCt++;
      mavRequestParamIdx(pwIdx[i]);
    } else {
      // Give up on this index and REMEMBER it. The old code freed the slot and
      // the gap scan immediately re-picked the same lowest index, so one dead
      // index wedged the front of the queue for the whole session.
      pwRingAdd(pwIdx[i]);
      pwTry[i] = 0xFF;
      pwDeadRun++;                  // a run of unanswered probes == end of table
      pwLastProgressMs = now;       // learning an index is dead IS progress: the
                                    // stall watchdog must not undo it
    }
  }

  // --- issue the next request when the pace allows ------------------------
  if (now - pwLastReq < pwPaceMs) return;
  int slot = -1;
  for (int i = 0; i < PW_SLOTS; i++) if (pwTry[i] == 0xFF) { slot = i; break; }
  if (slot < 0) return;                             // both in flight
  // A vehicle that never reports param_count must still be walkable, so the
  // scan reaches only a small window past the frontier: that is what discovers
  // where the table ends without probing all 1536 slots.
  int lim = (int)pwBaseIdx + PW_END_RUN;
  if (want > pwBaseIdx && (int)want + 1 > lim) lim = (int)want + 1;  // trust a bigger count
  if (lim > TLM_PARAM_MAX) lim = TLM_PARAM_MAX;
  int gap = -1;
  for (int i = (int)pwBaseIdx; i < lim; i++) {
    if (paramHave(i) || pwRingHas((uint16_t)i)) continue;   // done, or gave up
    bool inflight = false;
    for (int k = 0; k < PW_SLOTS; k++)
      if (pwTry[k] != 0xFF && pwIdx[k] == (uint16_t)i) { inflight = true; break; }
    if (!inflight) { gap = i; break; }
  }
  if (gap < 0) {
    if (pwDeadRun >= PW_END_RUN) {
      // the frontier stayed silent for a full probe run: the table really is
      // this small. Pin the size so the page stops showing it as fetching.
      tlmLock();
      if (paramWant < pwBaseIdx) paramWant = pwBaseIdx;
      tlmUnlock();
      pwClear();
    }
    return;                              // otherwise: everything is in flight
  }
  pwIdx[slot] = (uint16_t)gap;
  pwMs[slot]  = now;
  pwTry[slot] = 0;
  pwLastReq   = now;
  paramTxCt++;
  mavRequestParamIdx((uint16_t)gap);
}

static void pallEnter() {
  pwClear();
  pwRingClrAll();
  pwBaseIdx = 0;
  pwDeadRun = 0;
  pwLastProgressMs = millis();
  pwPaceMs = PW_PACE_START;
  pwLastReq = 0;
  pwGot = 0;
  pwTimeouts = 0;
  pwTickMs = millis();
  paramPps = 0.0f;
  // land on the group list, or straight on results when returning from the
  // search keyboard with a filter in place
  pallMode  = pallFilter[0] ? 1 : 0;
  pallSel   = 0;
  pallScroll = 0;
  pallEdit  = false;
}
// store index of the sel-th match (sel is 1-based; 0 = search row) -> -1
static int pallResolve(int sel, ParamSlot *out) {
  int r = -1;
  tlmLock();
  int m = -1;
  for (int i = 0; i < paramStoreCount; i++) {
    if (!pallMatchL(i)) continue;
    if (++m == sel - 1) {
      r = i;
      if (out) *out = paramStore[i];
      break;
    }
  }
  tlmUnlock();
  return r;
}

// ---------------- full parameter list page -----------------------------------
// Two-level browser, Mission Planner style: a scrollable list of GROUPS with
// per-group counts, drilled into one group's parameters; the search row flattens
// the whole table. Values diff-refresh from paramStoreGen (throttled in loop()).
// Layout (320x240, HEADER_H=24): title 26..42, search 46..64, 3 px fetch bar
// 66..69, list 70..214 (8 rows x 18), diagnostics 214..224, footer 224..240.
#define PALL_LT   (HEADER_H + 46)      // list top
#define PALL_RH   18                   // row height
#define PALL_VIS  8                    // rows on screen
static void drawPall() {
  // no body clear: rows paint their own bg and every strip (title, search, bar,
  // diagnostics, footer) clears only its own region, so the 4 Hz value refresh
  // and the running fetch bar never strobe the whole page
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Parameters", 4, HEADER_H + 2, 2);

  // keep the group table in sync with the store (throttled: re-walking 1500
  // entries at the 4 Hz refresh rate would be pointless work)
  uint32_t sgen; tlmLock(); sgen = paramStoreGen; tlmUnlock();
  if (sgen != pallCatGen && millis() - pallCatMs > 1000) {
    pallCatMs = millis(); pallCatGen = sgen;
    tlmLock(); pallCatsRebuildL(); tlmUnlock();
  }

  // progress state for the fetch bar
  int seen; uint16_t want; uint32_t pLast;
  tlmLock(); seen = paramSeenCount(); want = paramTotal; pLast = paramLastMs; tlmUnlock();
  const bool fetching = mavReady() && (want == 0 || seen < (int)want);

  // title-right: store size, or fetch progress while downloading
  tft.fillRect(SCREEN_W - 132, HEADER_H + 2, 128, 16, TFT_BLACK);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(fetching ? COL_ACC : COL_MUTED, TFT_BLACK);
  if (fetching) tft.drawString(String(seen) + "/" + String(want ? want : 0),
                              SCREEN_W - 14, HEADER_H + 6, 1);
  else          tft.drawString(String(want ? want : paramStoreCount) + " params",
                              SCREEN_W - 14, HEADER_H + 6, 1);
  tft.fillCircle(SCREEN_W - 8, HEADER_H + 9, 3,
                 (pLast && (millis() - pLast) < 1500) ? COL_GOOD : COL_DIM);

  // ---- search row (selection index 0) ------------------------------------
  {
    const int sy = HEADER_H + 22;
    bool sCur = (pallSel == 0);
    tft.fillRect(2, sy, SCREEN_W - 4, 18, sCur ? COL_LINE : TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(sCur ? TFT_WHITE : COL_MUTED, sCur ? COL_LINE : TFT_BLACK);
    tft.drawString("Search", 8, sy + 5, 1);
    tft.setTextColor(pallFilter[0] ? (sCur ? TFT_WHITE : COL_ACC) : COL_DIM,
                     sCur ? COL_LINE : TFT_BLACK);
    tft.drawString(pallFilter[0] ? String(pallFilter) : String("(any name)"),
                   58, sy + 5, 1);
  }

  // ---- 3 px fetch bar (only while a download is in progress) --------------
  {
    const int by = HEADER_H + 42;
    tft.fillRect(2, by, SCREEN_W - 4, 4, TFT_BLACK);
    if (fetching) {
      const int bx = 4, bw = SCREEN_W - 8;
      tft.drawRect(bx, by, bw, 3, COL_DIM);
      int fill = want ? ((bw - 2) * (int)((float)seen * 100.0f / (float)want)) / 100
                      : (int)((millis() / 8) % (uint32_t)(bw - 2));
      if (fill > bw - 2) fill = bw - 2;
      if (fill > 0) tft.fillRect(bx + 1, by + 1, fill, 1, COL_ACC);
    }
  }

  // ---- the list ----------------------------------------------------------
  const bool params = pallShowParams();
  const int  rows   = pallRows();
  int sel = pallSel - 1;                        // 0-based row, -1 = search
  if (sel < 0) sel = 0;
  if (sel >= rows) sel = rows > 0 ? rows - 1 : 0;
  if (sel < pallScroll)                pallScroll = sel;
  if (sel > pallScroll + PALL_VIS - 1) pallScroll = sel - PALL_VIS + 1;
  if (pallScroll < 0) pallScroll = 0;
  if (rows <= PALL_VIS) pallScroll = 0;


  // one locked pass: copy the visible window out (never draw while holding it)
  struct Vis { char id[17]; float v; uint8_t ty; uint8_t ok; };
  Vis vis[PALL_VIS];
  int visN = 0, total = 0, matches = 0;
  if (params) {
    tlmLock();
    total = paramStoreCount;
    int m = -1;
    for (int i = 0; i < paramStoreCount; i++) {
      if (!pallMatchL(i)) continue;
      m++;
      if (m >= pallScroll && m < pallScroll + PALL_VIS && visN < PALL_VIS) {
        strncpy(vis[visN].id, paramStore[i].id, 16); vis[visN].id[16] = 0;
        vis[visN].v  = paramStore[i].value;
        vis[visN].ty = paramStore[i].type;
        vis[visN].ok = paramStore[i].valid;
        visN++;
      }
    }
    matches = m + 1;
    tlmUnlock();
  } else {
    visN = pallCatN + 1 - pallScroll;             // groups visible from here
    if (visN < 0) visN = 0;
    if (visN > PALL_VIS) visN = PALL_VIS;
    tlmLock(); total = paramStoreCount; tlmUnlock();
    matches = pallCatN + 1;
  }

  // erase rows the window no longer covers (filter shrank / list emptied)
  static int lastVisN = 0;
  if (visN < lastVisN)
    tft.fillRect(2, PALL_LT + visN * PALL_RH, SCREEN_W - 4,
                 (lastVisN - visN) * PALL_RH, TFT_BLACK);
  lastVisN = visN;

  for (int r = 0; r < visN; r++) {
    const int mi = pallScroll + r;                 // row index in this list
    const bool cur = (mi + 1 == pallSel);
    const int y = PALL_LT + r * PALL_RH;
    tft.fillRect(2, y, SCREEN_W - 4, PALL_RH - 1, cur ? COL_LINE : TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    if (!params) {
      // ---- group row: name (big) + count (small) + chevron ---------------
      const bool all = (mi == 0);
      const char *name = all ? "ALL" : pallCatTab[mi - 1];
      const int cnt = all ? total : (int)pallCatCnt[mi - 1];
      tft.setTextColor(cur ? TFT_WHITE : (all ? COL_ACC : TFT_SILVER),
                       cur ? COL_LINE : TFT_BLACK);
      tft.drawString(name, 10, y + 1, 2);
      char c[12]; snprintf(c, sizeof(c), "%d", cnt);
      tft.setTextDatum(TR_DATUM);
      tft.setTextColor(cur ? TFT_WHITE : COL_MUTED, cur ? COL_LINE : TFT_BLACK);
      tft.drawString(c, SCREEN_W - 22, y + 5, 1);
      tft.setTextColor(cur ? COL_ACC : COL_DIM, cur ? COL_LINE : TFT_BLACK);
      tft.drawString(">", SCREEN_W - 12, y + 5, 1);
      tft.setTextDatum(TL_DATUM);
    } else {
      // ---- parameter row: id left, value right ---------------------------
      const bool editing = pallEdit && (mi + 1 == pallEditRow);
      tft.setTextColor(cur ? TFT_WHITE : TFT_SILVER, cur ? COL_LINE : TFT_BLACK);
      tft.drawString(vis[r].id, 8, y + 5, 1);
      String right;
      if (editing)        right = String(pallEditVal, paramDec(vis[r].ty));
      else if (vis[r].ok) right = String(vis[r].v, paramDec(vis[r].ty));
      else                right = "--";
      tft.setTextDatum(TR_DATUM);
      tft.setTextColor(editing ? COL_ACC : (cur ? TFT_WHITE : COL_MUTED),
                       cur ? COL_LINE : TFT_BLACK);
      tft.drawString(right, SCREEN_W - 18, y + 5, 1);
      tft.setTextDatum(TL_DATUM);
    }
  }

  if (visN == 0) {
    tft.fillRect(2, PALL_LT, SCREEN_W - 4, PALL_RH, TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(COL_MUTED, TFT_BLACK);
    tft.drawString(params ? (total ? "no matches" : "waiting for vehicle")
                          : "no groups yet",
                   8, PALL_LT + 5, 1);
  }

  // ---- scrollbar: makes "this list scrolls" visible at a glance ----------
  if (rows > PALL_VIS) {
    const int x = SCREEN_W - 5, h = PALL_VIS * PALL_RH;
    tft.drawFastVLine(x, PALL_LT, h, COL_DIM);
    int th = (h * PALL_VIS) / rows;
    if (th < 12) th = 12;
    int ty = PALL_LT + (h - th) * pallScroll / (rows - PALL_VIS);
    tft.fillRect(x - 1, ty, 2, th, COL_MUTED);
  }

  // ---- diagnostics line (above the footer) -------------------------------
  {
    uint32_t rx, tx;
    tlmLock(); rx = paramReplyCount; tx = paramTxCt; tlmUnlock();
    char d[48];
    if (params) snprintf(d, sizeof(d), "%d/%d  ", matches, total);
    else        snprintf(d, sizeof(d), "%d groups  ", pallCatN);
    size_t o = strlen(d);
    if (fetching)
      snprintf(d + o, sizeof(d) - o, "tx %lu rx %lu %.1f/s",
               (unsigned long)tx, (unsigned long)rx, (double)paramPps);
    else
      snprintf(d + o, sizeof(d) - o, "%s", mavReady() ? "complete" : "no uplink");
    tft.fillRect(0, HEADER_H + 190, SCREEN_W, 12, TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor((fetching && tx && !rx) ? COL_BAD : COL_MUTED, TFT_BLACK);
    tft.drawString(fitWide(String(d), SCREEN_W - 8), 8, HEADER_H + 190, 1);
  }

  // ---- footer hint -------------------------------------------------------
  tft.fillRect(0, SCREEN_H - 16, SCREEN_W, 16, TFT_BLACK);
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(pallEdit ? COL_ACC : COL_MUTED, TFT_BLACK);
  const char *hint;
  if (pallEdit)    hint = "rot:adjust  click:save  hold:cancel";
  else if (params) hint = "click:edit   hold:back to groups";
  else             hint = "click:open group   hold:back";
  tft.drawString(hint, 6, SCREEN_H - 2, 1);
  tft.setTextDatum(TL_DATUM);
}

static void pallActivate() {
  if (pallSel == 0) {                          // search row -> keyboard
    strncpy(kbBuf, pallFilter, sizeof(kbBuf) - 1);
    kbBuf[sizeof(kbBuf) - 1] = 0;
    kbLen = strlen(kbBuf); kbCursor = 0;
    kbTgt = KB_PARAM_SEARCH;
    goScreen(SCR_KEYS);
    return;
  }
  if (!pallShowParams()) {                     // group list -> drill in
    const int row = pallSel - 1;
    if (row < 0 || row > pallCatN) return;
    pallGroup = (row == 0) ? -1 : (row - 1);   // row 0 == ALL
    pallMode  = 1;
    pallFilter[0] = 0;                         // a group browse is unfiltered
    pallScroll = 0;
    pallSel = 1;
    drawPall();
    return;
  }
  ParamSlot sl;
  const int mi = pallSel;                      // 1-based position in the list
  if (pallResolve(mi, &sl) < 0) return;
  if (pallEdit && mi == pallEditRow) {         // tap the edited row again = save
    mavSetParam(sl.id, pallEditVal, sl.type);  // vehicle echoes a PARAM_VALUE
    pallEdit = false;
    mavRequestParam(sl.id);                    // re-read in case it clamped
  } else if (!pallEdit) {
    pallEdit = true;                           // tap = enter edit
    pallEditRow = mi;
    pallEditVal = sl.value;
  } else {
    pallEdit = false;                          // tapped another row: cancel
  }
  drawPall();
}

static void drawCmds() {
  Telemetry s;
  tlmSnapshot(s);
  // header: title + uplink state
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(COL_ACC, TFT_BLACK);
  tft.drawString("Commands", 4, HEADER_H + 2, 2);
  tft.fillRect(SCREEN_W - 90, HEADER_H + 2, 86, 16, TFT_BLACK);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(mavReady() ? COL_GOOD : COL_MUTED, TFT_BLACK);
  tft.drawString(mavReady() ? "uplink ok" : "no uplink", SCREEN_W - 4, HEADER_H + 6, 1);
  tft.setTextDatum(TL_DATUM);
  // vehicle state — or, when the telemetry source isn't MAVLink, the reason
  // nothing here can possibly work (the page used to fail silently)
  if (tlmSource != TLM_MAVLINK) {
    tft.setTextColor(COL_BAD, TFT_BLACK);
    tft.drawString(String(tlmSourceName(tlmSource)) + ": set Telemetry>MAVLink",
                   4, HEADER_H + 28, 1);
  } else {
    String st = "MODE " + String(s.mode) + (s.armed ? "  ARMED" : "  SAFE");
    tft.setTextColor(s.armed ? COL_BAD : COL_SOFT, TFT_BLACK);
    tft.drawString(st, 4, HEADER_H + 26, 2);
  }
  // command state: retrying / vehicle's answer / never sent. This strip is the
  // whole diagnosis - "nothing happened" is now one of four visible states.
  tft.fillRect(0, HEADER_H + 46, SCREEN_W, 18, TFT_BLACK);
  tft.setTextDatum(TL_DATUM);
  {
    const uint32_t nowMs = millis();
    char b[46];
    if (cmdTx.active) {
      snprintf(b, sizeof(b), "cmd %u sent, waiting ack %u/%u",
               (unsigned)cmdTx.id, (unsigned)cmdTx.tries, (unsigned)CMD_MAX_TRIES);
      tft.setTextColor(COL_ACC, TFT_BLACK);
      tft.drawString(b, 4, HEADER_H + 50, 1);
    } else if (cmdTx.id && cmdTx.doneMs && nowMs - cmdTx.doneMs < 8000) {
      if (cmdTx.err == CMD_ERR_NOLINK) {       // refused locally, no uplink
        snprintf(b, sizeof(b), "cmd %u NOT sent - no uplink", (unsigned)cmdTx.id);
        tft.setTextColor(COL_BAD, TFT_BLACK);
      } else if (cmdTx.err == CMD_ERR_TX) {    // the socket refused the frame
        snprintf(b, sizeof(b), "cmd %u: TX failed (socket)", (unsigned)cmdTx.id);
        tft.setTextColor(COL_BAD, TFT_BLACK);
      } else if (!cmdTx.acked) {               // all tries sent, no answer
        snprintf(b, sizeof(b), "cmd %u: no ACK in %u tries",
                 (unsigned)cmdTx.id, (unsigned)cmdTx.tries);
        tft.setTextColor(COL_BAD, TFT_BLACK);
      } else {                                 // the vehicle's own verdict
        if (cmdTx.id == CMD_TEST_LINK && cmdTx.result == 0) {
          // the probe names the outcome rather than the command id: this is
          // the answer to "is the uplink working at all?"
          snprintf(b, sizeof(b), "uplink OK - FC answers commands");
        } else {
          snprintf(b, sizeof(b), "cmd %u: %s",
                   (unsigned)cmdTx.id, mavResultName(cmdTx.result));
        }
        tft.setTextColor(cmdTx.result == 0 ? COL_GOOD : COL_BAD, TFT_BLACK);
      }
      tft.drawString(b, 4, HEADER_H + 50, 1);
    } else if (s.ackMs && (millis() - s.ackMs) < 3000) {
      tft.setTextColor(COL_SOFT, TFT_BLACK);
      tft.drawString(String("vehicle ack: cmd ") + String(s.ackCmd) + " res " +
                     String(s.ackResult), 4, HEADER_H + 50, 1);
    }
  }
  const char *items[5] = { "Arm", "Disarm", "Return to launch", "Test link", "Back" };
  int top = HEADER_H + 64, y = top;
  for (int i = 0; i < 5; i++) {
    bool cur = (i == cmdSel);
    tft.fillRect(2, y, SCREEN_W - 4, 20, cur ? COL_LINE : TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(cur ? TFT_WHITE : (i == 4 ? COL_MUTED : TFT_SILVER), cur ? COL_LINE : TFT_BLACK);
    tft.drawString(items[i], 10, y + 2, 2);
    y += 22;
  }
  // Uplink diagnostics, always visible: WHERE frames go, how many the socket
  // accepted, how many were refused, and how many COMMAND_ACKs ever came back.
  // "acks 0" with "tx" climbing is the definitive signature of a one-way link
  // (frames leave the GCS, the vehicle never answers) - which no amount of
  // retrying can fix, and which used to be indistinguishable from a lost frame.
  {
    char d[46];
    snprintf(d, sizeof(d), "tgt %s:%u  tx %lu/%lu  acks %u",
             uplinkIp.toString().c_str(), (unsigned)tlmPort,
             (unsigned long)mavTxOk, (unsigned long)mavTxFail,
             (unsigned)s.ackCount);
    tft.fillRect(0, HEADER_H + 178, SCREEN_W, 12, TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(COL_DIM, TFT_BLACK);
    tft.drawString(fitWide(String(d), SCREEN_W - 8), 4, HEADER_H + 178, 1);
  }
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(COL_MUTED, TFT_BLACK);
  tft.drawString("rot:move  click:select  hold:back", 4, SCREEN_H - 2, 1);
  // The vehicle's own explanation, when it has one: a denied arm ALWAYS comes
  // with a STATUSTEXT ("PreArm: ..."), and this is where the operator looks for
  // it. Rows end at +208, footer owns the last 10 px, so this line sits between.
  tft.fillRect(0, HEADER_H + 190, SCREEN_W, 12, TFT_BLACK);
  if (s.alertCount) {
    const TlmAlert &a =
        s.alert[(uint8_t)((s.alertHead + TLM_ALERT_MAX - 1) % TLM_ALERT_MAX)];
    if ((uint32_t)(millis() - a.ms) < 30000u && a.text[0]) {
      tft.setTextDatum(TL_DATUM);
      tft.setTextColor(a.sev <= TLM_SEV_ERROR ? COL_BAD : COL_ACC, TFT_BLACK);
      tft.drawString(fitWide(String(a.text), SCREEN_W - 8), 4, HEADER_H + 190, 1);
    }
  }
  tft.setTextDatum(TL_DATUM);
}
// ---------------- Map --------------------------------------------------------
// Equirectangular world map (black ocean, white land outline) from worldmap.h.
// The base map is blitted once on entry; afterwards only the GPS pin box and
// the coordinate footer are repainted, so refreshing never flickers.
static constexpr int MAP_X = 0;
static constexpr int MAP_Y = HEADER_H + ((SCREEN_H - HEADER_H - WM_H) / 2);
static int  mapVehX = -1000, mapVehY = -1000;   // vehicle pin (telemetry GPS)
static bool mapVehOn = false;
static int  mapOwnX = -1000, mapOwnY = -1000;   // GCS own pin (Pico GPS)
static bool mapOwnOn = false;
static bool mapOwnFresh = false;                // pin colour: blue locked / red dropped

// draw white coastline pixels inside a map-coordinate box (ocean stays black)
static void mapBlitCoast(int x0, int y0, int x1, int y1) {
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x1 > WM_W) x1 = WM_W;
  if (y1 > WM_H) y1 = WM_H;
  for (int y = y0; y < y1; y++)
    for (int x = x0; x < x1; x++) {
      if (!wmLand(x, y)) continue;
      // coast = land touching ocean in the 4-neighbourhood (interior skipped)
      if (wmLand(x - 1, y) && wmLand(x + 1, y) && wmLand(x, y - 1) && wmLand(x, y + 1)) continue;
      tft.drawPixel(MAP_X + x, MAP_Y + y, TFT_WHITE);
    }
}

// --- small helpers ------------------------------------------------------------
// lat/lon -> screen (clamped inside the map rectangle)
static void mapProject(double lat, double lon, int &x, int &y) {
  x = MAP_X + (int)((lon + 180.0) / 360.0 * WM_W);
  y = MAP_Y + (int)((90.0 - lat) / 180.0 * WM_H);
  if (x < MAP_X) x = MAP_X;
  if (x >= MAP_X + WM_W) x = MAP_X + WM_W - 1;
  if (y < MAP_Y) y = MAP_Y;
  if (y >= MAP_Y + WM_H) y = MAP_Y + WM_H - 1;
}

// erase a pin's 15x15 box and restore the coastline underneath it
static void mapClearBox(int x, int y) {
  tft.fillRect(x - 7, y - 7, 15, 15, TFT_BLACK);
  mapBlitCoast(x - MAP_X - 7, y - MAP_Y - 7, x - MAP_X + 8, y - MAP_Y + 8);
}

// great-circle range in metres (+ optional initial bearing in degrees)
static float mapRangeBrg(double la1, double lo1, double la2, double lo2, float *brg) {
  const float R = 6371000.0f, D2R = (float)M_PI / 180.0f;
  float dLa = (float)(la2 - la1) * D2R, dLo = (float)(lo2 - lo1) * D2R;
  float sLa1 = sinf((float)la1 * D2R), cLa1 = cosf((float)la1 * D2R);
  float sLa2 = sinf((float)la2 * D2R), cLa2 = cosf((float)la2 * D2R);
  float a = sinf(dLa / 2) * sinf(dLa / 2) + cLa1 * cLa2 * sinf(dLo / 2) * sinf(dLo / 2);
  if (brg) {
    float y = sinf(dLo) * cLa2;
    float x = cLa1 * sLa2 - sLa1 * cLa2 * cosf(dLo);
    float b = atan2f(y, x) * 180.0f / (float)M_PI;
    if (b < 0) b += 360.0f;
    *brg = b;
  }
  return R * 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
}

static String mapCoordStr(double lat, double lon) {
  return String(fabs(lat), 5) + (lat >= 0 ? "N " : "S ") +
         String(fabs(lon), 5) + (lon >= 0 ? "E" : "W");
}

// refresh the pins + footer only; the base map is left untouched
static void updateMapOverlay() {
  Telemetry s;
  tlmSnapshot(s);

  // vehicle position from telemetry (fresh within TLM_STALE_MS)
  bool vehOk = s.haveGps && s.sats >= 4 && s.anyMs &&
               (millis() - s.anyMs) < TLM_STALE_MS && (s.lat != 0.0 || s.lon != 0.0);
  // GCS own position from the Pico GPS: fresh fix = blue pin; when the
  // satellite drops we keep showing the last known position, but in red
  bool ownFresh = gcsFix && (millis() - gcsFixMs) <= 3500;
  bool ownPos = (gcsLat != 0.0 || gcsLon != 0.0);   // any stored position at all

  int vx = 0, vy = 0, ox = 0, oy = 0;
  if (vehOk) mapProject(s.lat, s.lon, vx, vy);
  if (ownPos) mapProject(gcsLat, gcsLon, ox, oy);

  bool changed = (vehOk != mapVehOn) || (ownPos != mapOwnOn) ||
                 (vehOk && (vx != mapVehX || vy != mapVehY)) ||
                 (ownPos && (ox != mapOwnX || oy != mapOwnY)) ||
                 (ownPos && ownFresh != mapOwnFresh);   // colour flip blue<->red
  if (changed) {
    // clear BOTH old boxes first (they can overlap), restore coast, then draw
    if (mapVehOn) mapClearBox(mapVehX, mapVehY);
    if (mapOwnOn) mapClearBox(mapOwnX, mapOwnY);
    if (vehOk) {   // vehicle: red circle + amber crosshair
      tft.drawCircle(vx, vy, 3, COL_BAD);
      tft.fillCircle(vx, vy, 1, COL_BAD);
      tft.drawFastHLine(vx - 6, vy, 4, COL_ACC);
      tft.drawFastHLine(vx + 3, vy, 4, COL_ACC);
      tft.drawFastVLine(vx, vy - 6, 4, COL_ACC);
      tft.drawFastVLine(vx, vy + 3, 4, COL_ACC);
      mapVehX = vx; mapVehY = vy;
    }
    if (ownPos) {  // own: blue ring+dot while locked, red once the sat drops
      uint16_t pc = ownFresh ? TFT_BLUE : COL_BAD;
      tft.drawCircle(ox, oy, 4, pc);
      tft.fillCircle(ox, oy, 2, pc);
      mapOwnX = ox; mapOwnY = oy;
    }
    mapVehOn = vehOk;
    mapOwnOn = ownPos;
    mapOwnFresh = ownFresh;
  }

  // two-line footer: own position on top, vehicle + range/bearing below.
  // Each line is cached and only its own strip is cleared when that line's
  // text actually changed - the old code blanked the whole footer every
  // 500 ms (a visible 2 Hz blink).
  String l1, l2;
  uint16_t c1, c2;
  if (ownFresh) {
    c1 = TFT_CYAN;
    l1 = "own " + mapCoordStr(gcsLat, gcsLon) + "  " +
         String(gcsSats) + "sat hdop" + String(gcsHdop, 1);
  } else {
    c1 = COL_MUTED; l1 = "own: no GPS fix";
  }
  if (vehOk) {
    c2 = COL_GOOD;
    l2 = "veh " + mapCoordStr(s.lat, s.lon);
    if (ownFresh) {
      float brg = 0;
      float rm = mapRangeBrg(gcsLat, gcsLon, s.lat, s.lon, &brg);
      if (rm < 1000.0f) l2 += "  " + String((int)rm) + "m";
      else              l2 += "  " + String(rm / 1000.0f, 1) + "km";
      l2 += " " + String(brg, 0) + "deg";
    }
  } else {
    c2 = COL_MUTED; l2 = "veh: no telemetry fix";
  }

  static uint32_t fGen = 0;
  static String p1, p2;
  static uint16_t k1 = 0, k2 = 0;
  bool gdiff = (fGen != uiGen);              // screen was redrawn underneath
  if (gdiff || l1 != p1 || c1 != k1) {
    p1 = l1; k1 = c1;
    tft.fillRect(0, SCREEN_H - 26, SCREEN_W, 13, TFT_BLACK);
    tft.setTextDatum(BL_DATUM);
    tft.setTextColor(c1, TFT_BLACK);
    tft.drawString(l1, 14, SCREEN_H - 14, 1);
  }
  // GPS heartbeat: pulses while gps: messages are arriving (the 2 Hz poll is
  // the blink phase) and sits solid dim once the beat stops. Drawn after the
  // line-1 strip clear so the repaint can't eat it.
  {
    bool beat = (millis() - gcsFixMs) <= 2000;
    bool phase = (millis() / 500) & 1;
    tft.fillCircle(7, SCREEN_H - 18, 3, (beat && phase) ? TFT_CYAN : COL_DIM);
  }
  if (gdiff || l2 != p2 || c2 != k2) {
    p2 = l2; k2 = c2;
    tft.fillRect(0, SCREEN_H - 13, SCREEN_W, 13, TFT_BLACK);
    tft.setTextDatum(BL_DATUM);
    tft.setTextColor(c2, TFT_BLACK);
    tft.drawString(l2, 4, SCREEN_H - 3, 1);
  }
  fGen = uiGen;
}

// full base draw - called once when the screen is entered
static void drawMap() {
  tft.fillRect(0, HEADER_H, SCREEN_W, SCREEN_H - HEADER_H, TFT_BLACK);
  mapBlitCoast(0, 0, WM_W, WM_H);
  mapVehX = mapVehY = mapOwnX = mapOwnY = -1000;
  mapVehOn = mapOwnOn = false;
  updateMapOverlay();
}

// ---------------- HUD ------------------------------------------------------
static bool tlmLive() { return tlm.anyMs && (millis() - tlm.anyMs) < TLM_STALE_MS; }

// 16-point compass label for a heading in degrees (HUD + home bearing)
static const char *compassName(float deg) {
  static const char *pts[16] = { "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
                                 "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW" };
  int i = (int)((deg + 11.25f) / 22.5f) % 16;
  if (i < 0) i += 16;
  return pts[i];
}

// trim text to a pixel width in the big font (STATUSTEXT can be 50 chars)
static String fitWide(const String &s, int maxW) {
  if (tft.textWidth(s, 2) <= maxW) return s;
  String o = s;
  while (o.length() > 2 && tft.textWidth(o + "..", 2) > maxW) o.remove(o.length() - 1);
  return o + "..";
}

// ---- FC status banner (Mission Planner style) -----------------------------
// Which messages the banner shows right now (newest first, max 3), and the
// hold-timer state machine. Called once per HUD frame before anything is
// drawn, so the caller knows the overlay rectangle up front.
static int alertCollect(const Telemetry &t, uint32_t nowMs,
                        char line[3][TLM_ALERT_LEN], uint8_t sev[3]) {
  if (t.alertCount == 0) return 0;
  const uint8_t newest = (uint8_t)((t.alertHead + TLM_ALERT_MAX - 1) % TLM_ALERT_MAX);
  const TlmAlert &na = t.alert[newest];
  // A new arrival re-arms the hold timer. Keyed on the monotonic arrival
  // sequence, not the timestamp: two messages can share a millisecond (and the
  // dedupe path deliberately keeps the same timestamp), which would otherwise
  // either miss the re-arm or latch the banner forever.
  if (na.seq != alertTrigSeq) {
    alertTrigSeq = na.seq;
    alertTrigMs  = millis();
    alertHoldMs  = !alertWorthy(na.sev) ? 0
                 : (na.sev <= TLM_SEV_ERROR ? 12000u : 7000u);
  }
  if (!alertsVisible()) return 0;

  int n = 0;
  for (int k = 0; k < t.alertCount && n < 3; k++) {
    const TlmAlert &a = t.alert[(uint8_t)((t.alertHead + TLM_ALERT_MAX - 1 - k) % TLM_ALERT_MAX)];
    if (!alertWorthy(a.sev)) continue;
    if ((uint32_t)(nowMs - a.ms) > 60000u) continue;      // stale: don't stack it
    memcpy(line[n], a.text, TLM_ALERT_LEN);
    sev[n] = a.sev;
    n++;
  }
  return n;
}

// Paint the banner: up to three recent ERROR/WARNING texts in big type on an
// opaque black panel with a severity-coloured frame. `covered` = something
// underneath repainted this frame, so it must be painted again on top.
static void drawAlerts(char line[3][TLM_ALERT_LEN], const uint8_t *sev, int n, bool covered) {
  static uint32_t aGen = 0;                       // uiGen at the last paint
  static uint32_t aSig = 0;                       // hash of what is on screen
  if (n <= 0) { aSig = 0; return; }

  uint32_t sig = 2166136261u;                     // FNV-1a over text + severity
  for (int i = 0; i < n; i++) {
    for (const char *p = line[i]; *p; p++) sig = (sig ^ (uint8_t)*p) * 16777619u;
    sig = (sig ^ sev[i]) * 16777619u;
  }
  if (aGen == uiGen && aSig == sig && !covered) return;   // already on screen
  aGen = uiGen; aSig = sig;

  const int bx = 4, bw = SCREEN_W - 8;
  const int bh = alertH(n);
  bool hard = false;                                       // any ERROR or worse?
  for (int i = 0; i < n; i++) if (sev[i] <= TLM_SEV_ERROR) hard = true;
  const uint16_t edge = hard ? COL_BAD : COL_ACC;

  tft.fillRect(bx, ALERT_BY, bw, bh, TFT_BLACK);           // opaque: hides the HUD
  tft.drawRect(bx, ALERT_BY, bw, bh, edge);
  tft.drawRect(bx + 1, ALERT_BY + 1, bw - 2, bh - 2, edge);  // 2 px frame
  tft.setTextDatum(MC_DATUM);
  for (int i = 0; i < n; i++) {
    tft.setTextColor(sev[i] <= TLM_SEV_ERROR ? COL_BAD : COL_ACC, TFT_BLACK);
    tft.drawString(fitWide(String(line[i]), bw - 16), bx + bw / 2, ALERT_BY + 11 + i * 20, 2);
  }
  tft.setTextDatum(TL_DATUM);
}

// --------------------------------------------------------------------------
// Global alert overlay
// --------------------------------------------------------------------------
// The banner must be able to appear over ANY screen, not just the HUD (which
// paints it inside its own frame).  Event-driven screens repaint on their own
// schedule, so while the banner is up this also runs a slow repair tick -
// repainting identical pixels is invisible, but it guarantees the banner wins a
// paint race with whatever is underneath it.
static void alertOverlay() {
  static uint32_t lastRepair = 0;
  Telemetry s;
  tlmSnapshot(s);
  char    alTxt[3][TLM_ALERT_LEN];
  uint8_t alSev[3];
  const int n = alertCollect(s, millis(), alTxt, alSev);
  bool repair = false;
  if (n > 0 && (uint32_t)(millis() - lastRepair) > 250) { lastRepair = millis(); repair = true; }
  drawAlerts(alTxt, alSev, n, repair);
}

static void drawHud(bool force) {
  // top status (self-gated: repaints only when one of its inputs changed)
  drawStatus();

  // Render from a consistent copy of the shared telemetry so we never hold the
  // mutex across the (comparatively slow) SPI pixel pushes below. `tlm` here
  // shadows the global; core 0 keeps filling the real one on the other core.
  Telemetry tlmSnap;
  tlmSnapshot(tlmSnap);
  const Telemetry &tlm = tlmSnap;

  // ---- FC alert overlay prep --------------------------------------------
  // The banner is drawn LAST, over the panels. The regions underneath keep
  // their normal self-gating: an earlier version bumped uiGen every frame while
  // an alert was up so nothing could punch through it, but that invalidated
  // EVERY cached region (status bar, rows, cells, bottom banner) at the 8 Hz
  // refresh rate and made the whole screen strobe. Instead we only repaint the
  // banner when its text changes or when something underneath it really did
  // repaint (alertCover, set below), and re-dirty everything ONCE when the
  // banner disappears so its pixels get overwritten.
  const uint32_t nowMs = millis();
  char    alTxt[3][TLM_ALERT_LEN];
  uint8_t alSev[3];
  const int  alN = alertCollect(tlm, nowMs, alTxt, alSev);
  const bool alertUp = (alN > 0);
  const int  alY1 = ALERT_BY + alertH(alN) - 1;
  auto underAlert = [&](int rY0, int rY1) {
    return alertUp && rY1 >= ALERT_BY && rY0 <= alY1;
  };
  static bool alertWasUp = false;
  if (alertWasUp && !alertUp) uiGen++;        // one restore repaint, then quiet
  alertWasUp = alertUp;
  bool alertCover = false;                    // anything repainted under it?

  // ---- artificial horizon (left) ----
  // the widget is ~44 KB of pixels: repaint it only when the attitude moved
  // (or on entry / after the screen was cleared) - a static horizon used to be
  // redrawn at 8 Hz for nothing.
  static uint32_t hzGen = 0;
  const int hx = 4, hy = HEADER_H + 2, hw = 148, hh = 148;
  float pit = tlm.haveAtt ? constrain(tlm.pitch, -89.0f, 89.0f) : 0.0f;
  float rol = tlm.haveAtt ? constrain(tlm.roll, -89.0f, 89.0f) : 0.0f;
  if (force || hzGen != uiGen) {
    hzGen = uiGen;
    HorizonStyle hs = horizonDefaultStyle();
    drawHorizon(tft, hx, hy, hw, hh, pit, rol, hs);
    if (underAlert(hy, hy + hh)) alertCover = true;
  }

  // heading: GPS course over ground when we have it, else the attitude yaw
  float hdg = tlm.haveGps ? tlm.gpsHdg : (tlm.haveAtt ? tlm.yaw : 0.0f);
  while (hdg < 0.0f)    hdg += 360.0f;
  while (hdg >= 360.0f) hdg -= 360.0f;
  // climb: whichever source this protocol provides (CRSF/MSP vario, VFR_HUD)
  const float climb = tlm.haveClimb ? tlm.climbMs : 0.0f;
  // home: HOME_POSITION when the vehicle reports one, else the first solid fix
  static bool hmLatched = false;
  static double hmLat = 0, hmLon = 0;
  if (tlm.haveHome) { hmLatched = true; hmLat = tlm.homeLat; hmLon = tlm.homeLon; }
  else if (!hmLatched && tlm.haveGps && tlm.sats >= 5 &&
           (fabs(tlm.lat) > 1e-3 || fabs(tlm.lon) > 1e-3)) {
    hmLatched = true; hmLat = tlm.lat; hmLon = tlm.lon;
  }
  float hmDist = -1.0f, hmBrg = 0.0f;
  // bearing from the VEHICLE to home (the direction to fly to get back)
  if (hmLatched && tlm.haveGps) hmDist = mapRangeBrg(tlm.lat, tlm.lon, hmLat, hmLon, &hmBrg);

  // ---- attitude strip under the horizon ---------------------------------
  {
    static uint32_t aGen = 0;
    static String aTxt;
    float yawN = tlm.yaw;                        // normalise -180..180 -> 0..360
    while (yawN < 0.0f)    yawN += 360.0f;
    while (yawN >= 360.0f) yawN -= 360.0f;
    String txt = tlm.haveAtt
        ? "P" + String(pit, 0) + " R" + String(rol, 0) + " Y" + String(yawN, 0)
        : "no attitude";
    if (aGen != uiGen || txt != aTxt) {
      aGen = uiGen; aTxt = txt;
      tft.fillRect(hx, hy + hh + 2, hw, 14, TFT_BLACK);
      tft.setTextDatum(TL_DATUM);
      tft.setTextColor(tlm.haveAtt ? COL_SOFT : COL_DIM, TFT_BLACK);
      tft.drawString(txt, hx, hy + hh + 2, 1);
      if (underAlert(hy + hh + 2, hy + hh + 15)) alertCover = true;
    }
  }

  // ---- primary data (right, big values) ---------------------------------
  const int px = hx + hw + 6, pw = SCREEN_W - px - 4;
  int y = hy + 2;
  tft.setTextDatum(TL_DATUM);
  // Every row repaints only when its value/colour changed (the whole label +
  // value strip is cleared first so a shrinking value can't leave ghost
  // digits behind). At rest the panel pushes zero pixels.
  static struct { String v; uint16_t c; uint32_t g; } rows[16] = {};
  int ri = 0;
  auto row = [&](const char *label, String value, uint16_t vc) {
    if (rows[ri].g != uiGen || rows[ri].v != value || rows[ri].c != vc) {
      rows[ri].v = value; rows[ri].c = vc; rows[ri].g = uiGen;
      tft.fillRect(px, y - 4, pw, 20, TFT_BLACK);
      tft.setTextDatum(TL_DATUM);
      tft.setTextColor(COL_MUTED, TFT_BLACK);
      tft.drawString(label, px, y, 1);
      tft.setTextColor(vc, TFT_BLACK);
      tft.setTextDatum(TR_DATUM);
      tft.drawString(value, SCREEN_W - 4, y - 3, 2);
      tft.setTextDatum(TL_DATUM);
      if (underAlert(y - 4, y + 15)) alertCover = true;
    }
    ri++;
    y += 20;
  };
  bool gpsOk = tlm.haveGps && (tlm.sats >= 4 || tlm.fixType >= 3);
  row("ALT", tlm.haveGps ? String(tlm.altM, 1) + "m"
                         : (tlm.haveBaro ? String(tlm.baroAltM, 1) + "m" : "--"),
      (tlm.haveGps || tlm.haveBaro) ? TFT_WHITE : COL_DIM);
  row("SPD", tlm.haveGps ? String(tlm.gsCmS / 100.0f, 1) + "m/s" : "--",
      gpsOk ? TFT_WHITE : COL_DIM);
  row("VS",  tlm.haveClimb ? String(climb, 1) + "m/s" : "--",
      !tlm.haveClimb ? COL_DIM
                     : (climb > 0.3f ? COL_GOOD : (climb < -0.3f ? TFT_CYAN : COL_SOFT)));
  row("HDG", (tlm.haveGps || tlm.haveAtt)
               ? String((int)(hdg + 0.5f) % 360) + " " + compassName(hdg) : "--",
      (tlm.haveGps || tlm.haveAtt) ? TFT_WHITE : COL_DIM);

  // ---- secondary readouts: 7 rows x 2 dense columns ----------------------
  {
    static uint32_t dGen = 0;
    if (dGen != uiGen) { dGen = uiGen; tft.drawFastHLine(px, hy + 82, pw, COL_DIM); }

    // battery / power
    String sBat = tlm.haveBat ? String(tlm.battV, 1) + "V" : "--";
    uint16_t cBat = !tlm.haveBat ? COL_DIM
                  : (tlm.battV < 3.3f * 3 ? COL_BAD : TFT_WHITE);
    String sPct = (tlm.haveBat && tlm.battRem <= 100) ? String(tlm.battRem) + "%" : "--";
    uint16_t cPct = !tlm.haveBat ? COL_DIM : (tlm.battRem < 20 ? COL_BAD : COL_GOOD);
    String sAmp = tlm.haveBat ? String(tlm.battA, 1) + "A" : "--";
    String sW   = tlm.haveBat ? String(tlm.battV * tlm.battA, 0) + "W" : "--";
    String sMah = tlm.haveBat ? String(tlm.battMah) : "--";
    String sThr = (tlm.haveVfr && tlm.thrPct > 0.0f) ? String((int)tlm.thrPct) + "%" : "--";
    // gps quality
    String sSat = tlm.haveGps ? String(tlm.sats) : "--";
    uint16_t cSat = !tlm.haveGps ? COL_DIM
                  : (tlm.sats >= 6 ? COL_GOOD : (tlm.sats >= 4 ? COL_ACC : COL_BAD));
    String sHdop = tlm.hdop > 0.0f ? String(tlm.hdop, 1) : "--";
    uint16_t cHdop = tlm.hdop <= 0.0f ? COL_DIM
                   : (tlm.hdop < 1.5f ? COL_GOOD : (tlm.hdop < 3.0f ? COL_ACC : COL_BAD));
    // link
    String sLq = tlm.haveLink ? String(tlm.dnLq) : "--";
    uint16_t cLq = !tlm.haveLink ? COL_DIM
                 : (tlm.dnLq > 70 ? COL_GOOD : (tlm.dnLq > 40 ? COL_ACC : COL_BAD));
    String sRssi = tlm.haveLink ? String(tlm.dnRssi) : "--";
    String sSnr  = tlm.haveLink ? String(tlm.dnSnr) : "--";
    String sAsp  = tlm.haveVfr ? String(tlm.airSpdMs, 1) : "--";
    // home vector
    String sHome = "--", sBrg = "--";
    uint16_t cHome = COL_DIM;
    if (hmDist >= 0.0f) {
      sHome = hmDist < 1000.0f ? String((int)hmDist) + "m"
                               : String(hmDist / 1000.0f, 1) + "km";
      sBrg  = String((int)(hmBrg + 0.5f) % 360) + compassName(hmBrg);
      cHome = TFT_WHITE;
    }

    const char *lbl[7][2] = {
      { "BAT",  "%"    }, { "AMP",  "W"    }, { "mAh",  "THR"  },
      { "SAT",  "HDOP" }, { "LQ",   "RSSI" }, { "SNR",  "ASP"  },
      { "HOME", "BRG"  }
    };
    String val[7][2] = {
      { sBat, sPct }, { sAmp, sW },  { sMah, sThr },
      { sSat, sHdop }, { sLq, sRssi }, { sSnr, sAsp },
      { sHome, sBrg }
    };
    const uint16_t cWhite = TFT_WHITE, cSoft = COL_SOFT;   // uint16_t vars: the
    // ternary theme macros are int, so using them in the braced list below
    // would be a narrowing conversion (-Wnarrowing)
    uint16_t cl[7][2] = {
      { cBat, cPct }, { cWhite, cSoft }, { cSoft, cSoft },
      { cSat, cHdop }, { cLq, cSoft }, { cSoft, cSoft },
      { cHome, cSoft }
    };
    static struct { String v; uint16_t c; uint32_t g; } cells[14] = {};
    int ci = 0, gy = hy + 86;
    for (int r = 0; r < 7; r++, gy += 12) {
      for (int col = 0; col < 2; col++, ci++) {
        if (cells[ci].g == uiGen && cells[ci].v == val[r][col] && cells[ci].c == cl[r][col])
          continue;
        cells[ci].v = val[r][col]; cells[ci].c = cl[r][col]; cells[ci].g = uiGen;
        const int cx0 = (col == 0) ? px : px + pw / 2 + 2;
        const int cxr = (col == 0) ? px + pw / 2 - 4 : SCREEN_W - 4;
        tft.fillRect(cx0, gy - 1, cxr - cx0 + 1, 11, TFT_BLACK);
        tft.setTextDatum(TL_DATUM);
        tft.setTextColor(COL_MUTED, TFT_BLACK);
        tft.drawString(lbl[r][col], cx0, gy, 1);
        tft.setTextDatum(TR_DATUM);
        tft.setTextColor(cl[r][col], TFT_BLACK);
        tft.drawString(val[r][col], cxr, gy, 1);
        if (underAlert(gy - 1, gy + 9)) alertCover = true;
      }
    }
    tft.setTextDatum(TL_DATUM);
  }

  // armed / mode banner - repaint only on a state change (it used to fillRect
  // + redraw every frame, wiping the text for a beat each time)
  {
    const int by = SCREEN_H - 42;          // 198..223; the hint strip owns 224..239
    static uint32_t bGen = 0;
    static bool bArmed = false, bHaveMode = false;
    static String bTxt, bMode;
    String txt = tlm.armed ? "ARMED" : (tlm.haveMode ? "SAFE" : "---");
    String mode = tlm.haveMode ? String(tlm.mode) : String("-");
    if (bGen != uiGen || tlm.armed != bArmed || tlm.haveMode != bHaveMode ||
        txt != bTxt || mode != bMode) {
      bGen = uiGen; bArmed = tlm.armed; bHaveMode = tlm.haveMode; bTxt = txt; bMode = mode;
      uint16_t bg = tlm.armed ? COL_BAD : 0x3186;
      tft.fillRect(hx, by, SCREEN_W - 2 * hx, 26, bg);
      tft.setTextDatum(ML_DATUM);
      tft.setTextColor(TFT_WHITE, bg);
      tft.drawString(txt, hx + 6, by + 13, 2);
      tft.setTextDatum(MR_DATUM);
      tft.setTextColor(TFT_SILVER, bg);
      tft.drawString(mode, SCREEN_W - hx - 6, by + 13, 2);
      tft.setTextDatum(TL_DATUM);
    }
  }

  // no-telemetry hint - only the hint strip is cleared, and only when the
  // message changes (switching branch now also erases the old text properly)
  {
    static uint32_t hGen = 0;
    static int8_t hState = -1;
    static String hTxt;
    int8_t st; String txt;
    if (!tlmLive()) {
      st = 0; txt = tlm.haveAtt ? "TLM stale" : "waiting for telemetry";
    } else if (!tlm.haveAtt && !tlm.haveBat && !tlm.haveGps) {
      // link is up (CRSF link-stats) but no flight data decoded yet
      st = 1; txt = String(tlmSourceName(tlmSource)) + ": link only - no flight data";
    } else {
      st = 2; txt = "click:menu  hold:wifi";
    }
    if (hGen != uiGen || st != hState || txt != hTxt) {
      hGen = uiGen; hState = st; hTxt = txt;
      tft.fillRect(0, SCREEN_H - 16, SCREEN_W, 16, TFT_BLACK);
      if (st == 2) {
        tft.setTextDatum(BL_DATUM);
        tft.setTextColor(COL_MUTED, TFT_BLACK);
        tft.drawString(txt, 4, SCREEN_H - 2, 1);
      } else {
        tft.setTextDatum(TC_DATUM);
        tft.setTextColor(COL_ACC, TFT_BLACK);
        tft.drawString(txt, SCREEN_W / 2, SCREEN_H - 12, 1);
      }
    }
  }

  // FC status banner last: it is an overlay and must sit on top of everything.
  // Repaints only when its text changed, the screen was cleared (uiGen), or a
  // region underneath it actually repainted this frame - never per frame, or
  // the banner itself would strobe at the refresh rate.
  drawAlerts(alTxt, alSev, alN, alertCover);
}
// ==========================================================================
// touch input (secondary to the Pico encoder)
// ==========================================================================
static bool tHaveLast = false;
static int16_t lastX = 0, lastY = 0;

static void handleTap(int16_t x, int16_t y) {
  if (scr == SCR_HUD) {
    if (alertsVisible()) { alertsDismiss(); return; }    // tap clears the alert banner
    goScreen(SCR_MENU); return;
  }
  if (scr == SCR_SPLASH)   { goScreen(SCR_WIFI); return; }
  if (scr == SCR_KNOWN) {
    int listTop = HEADER_H + 20;
    if (y < listTop) return;
    int row = (y - listTop) / ROW_H;
    if (row >= 0 && row < knownCount) { knownSel = row; knownJoin(knownSel); }
    return;
  }
  if (scr == SCR_WIFI) {
    int listTop = HEADER_H + 20;
    int rows = (SCREEN_H - listTop - 14) / ROW_H;
    if (y < listTop) return;
    int row = (y - listTop) / ROW_H;
    int idx = netScroll + row;
    if (row >= 0 && row < rows && idx < netCount) { netSel = idx; wifiSelect(); }
    return;
  }
  if (scr == SCR_MENU) {
    int top = HEADER_H + 26;
    int i = (y - top) / 22;
    if (i >= 0 && i < 7) { menuSel = i; menuActivate(); }
    return;
  }
  if (scr == SCR_SETTINGS) {
    int top = HEADER_H + 22;
    int i = (y - top) / 22;
    if (i >= 0 && i < 8) { setSel = i; settingsActivate(); }
    return;
  }
  if (scr == SCR_NET) {
    int top = HEADER_H + 26;
    int i = (y - top) / 28;
    if (i >= 0 && i < 5) { netMenuSel = i; netActivate(); }
    return;
  }
  if (scr == SCR_TLM) {
    int top = HEADER_H + 26;
    int i = (y - top) / 28;
    if (i >= 0 && i < 5) { tlmSel = i; tlmActivate(); }
    return;
  }
  if (scr == SCR_LEDS) {
    int top = HEADER_H + 26;
    int i = (y - top) / 28;
    if (i >= 0 && i < 3) { ledSel = i; ledActivate(); }
    return;
  }
  if (scr == SCR_NUM) {
    int top = HEADER_H + 48;
    int kh = (SCREEN_H - top - 18) / 4;
    int r = (y - top) / kh;
    if (r < 0 || r > 3) return;
    int c = x / (SCREEN_W / 4); if (c > 3) c = 3;
    int k = (r == 3 && c == 3) ? 11 : r * 4 + c;   // bottom-right cell = tall OK
    if (k < 0 || k > 14) return;
    numCursor = k;
    numKeyAt(k);
    return;
  }
  if (scr == SCR_PTUNE) {
    int top = HEADER_H + 26;
    int i = (y - top) / 28;
    if (i < 0 || i > NPARAMS) return;
    if (i == NPARAMS) { paramEditing = false; goScreen(SCR_PARAMS); return; } // Back -> submenu
    if (paramEditing) {
      if (i == paramSel) { paramsActivate(); }                                // tap selected row again = save
      else { paramEditing = false; paramSel = i; drawParams(); }              // cancel edit + move
    } else {
      paramSel = i; paramsActivate();                                         // select + edit
    }
    return;
  }
  if (scr == SCR_PARAMS) {
    int top = HEADER_H + 26;
    int i = (y - top) / 28;
    if (i >= 0 && i < 3) { pmSel = i; pmenuActivate(); }
    return;
  }
  if (scr == SCR_PALL) {
    const int sy = HEADER_H + 22;                            // search row
    if (y >= sy && y < sy + 18) { pallSel = 0; pallActivate(); return; }
    if (y < PALL_LT) return;                                 // fetch bar / gap
    const int r = (y - PALL_LT) / PALL_RH;
    if (r < 0 || r >= PALL_VIS) return;
    const int mi = pallScroll + r;                            // row in this list
    if (mi >= pallRows()) return;
    pallSel = mi + 1;
    pallActivate();
    return;
  }
  if (scr == SCR_CMDS) {
    int top = HEADER_H + 64;
    int i = (y - top) / 22;                 // mirrors drawCmds' row pitch
    if (i >= 0 && i < 5 && y >= top) { cmdSel = i; cmdsActivate(); }
    return;
  }
  if (scr == SCR_KEYS) {
    int top = HEADER_H + 46;
    int kh = (SCREEN_H - top - 16) / (KB_FULLROWS + 1);
    int r = (y - top) / kh;
    if (r < 0) return;
    if (r < KB_FULLROWS) {
      int c = x / (SCREEN_W / KB_PERROW);
      if (c >= KB_PERROW) c = KB_PERROW - 1;
      kbCursor = r * KB_PERROW + c;
      kbTypeAtCursor();
    } else if (r == KB_FULLROWS) {
      int f = x / (SCREEN_W / 4); if (f > 3) f = 3;
      kbCursor = KB_FULLROWS * KB_PERROW + f;
      kbTypeAtCursor();
    }
  }
}

static void pollTouch() {
  static uint32_t tDownMs = 0;   // press start, for the wedge guard below
  if (ts.touched()) {
    lastInputMs = millis();            // screen contact wakes a dimmed screen
    TS_Point p = ts.getPoint();
    int16_t x = constrain(map(p.x, TS_MINX, TS_MAXX, 0, SCREEN_W - 1), 0, SCREEN_W - 1);
    int16_t y = constrain(map(p.y, TS_MINY, TS_MAXY, 0, SCREEN_H - 1), 0, SCREEN_H - 1);
    if (!tDown) {
      tDown = true; downX = x; downY = y; dragDist = 0;
      lastX = x; lastY = y; tHaveLast = true;
      startScroll = netScroll;
      tDownMs = millis();
    } else if (millis() - tDownMs > 8000) {
      // wedge guard: the panel has reported "touched" for ever (leftover
      // pressure / a bad read). Drop the press WITHOUT firing a tap so the
      // next touch starts a fresh cycle - a single click can never die.
      tDown = false;
    } else {
      int dy = y - downY;
      dragDist = max(dragDist, (int)abs(dy));
      lastX = x; lastY = y;
      if (scr == SCR_WIFI && abs(dy) > 10) {
        int rows = (SCREEN_H - (HEADER_H + 20) - 14) / ROW_H;
        int shift = -dy / ROW_H;
        netScroll = constrain(startScroll + shift, 0, max(0, netCount - rows));
        drawWifiList();
      }
    }
  } else if (tDown) {
    tDown = false;
    if (dragDist <= 12 && tHaveLast) handleTap(lastX, lastY);
  }
}

// ==========================================================================
// Arduino entry points
// ==========================================================================
void setup() {
  Serial.begin(115200);
  tlmMux = xSemaphoreCreateMutex();   // guards shared telemetry across cores
  delay(200);
  Serial.println("\n[CYD GCS] starting...");

  touchSPI.begin(TOUCH_CLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
  ts.begin(touchSPI);
  ts.setRotation(1);

  tft.init();
  tft.setRotation(1);                 // landscape 320x240
  // Backlight PWM. 25 kHz, NOT the old 5 kHz: the PWM ripple on the rail couples
  // into the boost inductor (L1) and the MLCCs, and that envelope is what made the
  // coil whine audible -- the MT3608's own 1.2 MHz carrier is silent. Anything
  // above ~20 kHz is out of band. 8-bit duty matches briDuty() (0..255) and still
  // leaves headroom: at 25 kHz the LEDC can do log2(80e6/25e3) ~= 11 bits.
  // ledcAttach() returns false on an unsatisfiable freq/res pair, which would
  // leave the pin a plain GPIO (backlight stuck on, brightness dead) -- so check it.
  if (!ledcAttach(TFT_BL, 25000, 8)) Serial.println("[BL] ledcAttach failed");
  tft.setTextDatum(TL_DATUM);

  tft.fillScreen(TFT_NAVY);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_NAVY);
  tft.drawString("CYD GCS", SCREEN_W / 2, 90, 4);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.drawString("ELRS backpack HUD", SCREEN_W / 2, 128, 2);
  tft.setTextColor(COL_SOFT, TFT_NAVY);
  tft.drawString("2432S028R  " FW_VER, SCREEN_W / 2, 156, 1);
  tft.setTextDatum(TL_DATUM);

  loadCreds();
  lastInputMs = millis();
  applyBrightness();                   // honour saved level / undim at boot

  Serial1.begin(INPUT_LINK_BAUD, SERIAL_8N1, CYD_LINK_RX, CYD_LINK_TX);

  scr = SCR_SPLASH;
  delay(600);

  if (haveCreds) {
    scr = SCR_HUD;
    tft.fillScreen(TFT_BLACK);
    drawStatus(true);
    tft.setTextDatum(TC_DATUM);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("Joining " + String(ssid) + " ...", SCREEN_W / 2, SCREEN_H / 2, 2);
    tryIdx = 0;                             // walk the remembered list on boot
    beginConnect(ssid, pass);
  } else {
    goScreen(SCR_WIFI);
  }
}

void loop() {
  pollConnect();
  pollScan();
  pollTouch();
  pollInputLink();
  cmdPump();                           // keep resending an un-ACKed command
  if (mscActive) mscPoll();            // MSC owns UART0 while active
  // auto-dim: backlight drops to 8% after 2 min without input (Settings can
  // disable it); MSC mode never dims because the PC is using the port
  if (!mscActive) {
    bool wantDim = autoDim && !briEdit && (millis() - lastInputMs > DIM_MS);
    if (wantDim != dimmed) { dimmed = wantDim; applyBrightness(); }
  }
  // NOTE: UDP telemetry ingest now runs on core 0 (see tlmTask), so a burst of
  // MAVLink frames keeps flowing even while core 1 is painting the HUD.

  // link came up: greet the Pico and re-sync the LED state it tracks for us
  bool up = linkUp();
  if (up && !linkUpShown) {
    linkUpShown = true;
    Serial1.println("CYD:HI");
    if (ledOn[0]) Serial1.println("led1:on");
    if (ledOn[1]) Serial1.println("led2:on");
    if (scr == SCR_HUD) drawStatus();
  }
  else if (!up && linkUpShown) { linkUpShown = false; if (scr == SCR_HUD) drawStatus(); }

  // HUD refresh: redraw when attitude moves enough, else at ~8 Hz for data
  if (scr == SCR_HUD) {
    Telemetry s;
    tlmSnapshot(s); // consistent read of the shared telemetry
    static float lastP = 999, lastR = 999;
    static uint32_t lastDraw = 0;
    bool moved = (fabsf(s.pitch - lastP) > 0.25f) || (fabsf(s.roll - lastR) > 0.25f);
    bool due = (millis() - lastDraw) > 120;
    if (moved || due) {
      drawHud(moved);
      lastP = s.pitch; lastR = s.roll; lastDraw = millis();
    }
  }

  // header stays live on the non-HUD screens too (battery, indicators) -
  // drawStatus self-gates, so this costs nothing when nothing changed
  static uint32_t lastHdr = 0;
  if (scr != SCR_HUD && scr != SCR_SPLASH && scr != SCR_MSC && (millis() - lastHdr > 1000)) {
    lastHdr = millis();
    drawStatus();
  }

  static uint32_t lastChk = 0;
  static uint32_t lastMap = 0;

  // Map: refresh only the GPS pin + coordinate footer (cheap; base map stays)
  if (scr == SCR_MAP && (millis() - lastMap > 500)) {
    lastMap = millis();
    updateMapOverlay();
  }

  // Commands / Basic tuning / Full list / Telemetry: refresh only when data
  // actually changes (armed/mode/ack, paramStoreGen, or the tlm status text) -
  // avoids a flickering redraw. The full-list page needs a much tighter gate:
  // its paramPump() paces requests itself (70 ms), and a 100 ms gate here would
  // silently cap the download at 10 params/s.
  if (scr == SCR_PALL) {
    // Full list: pump every loop iteration (it paces its own requests), and
    // repaint when the store grows.
    paramPump();
    static uint32_t sPg = 0; static bool sReady = false; static uint32_t lastDraw = 0;
    bool ready = mavReady();
    uint32_t pg; tlmLock(); pg = paramStoreGen; tlmUnlock();
    if ((pg != sPg || ready != sReady) && millis() - lastDraw > 250) {
      sPg = pg; sReady = ready; lastDraw = millis();
      drawPall();
    }
  } else if (scr == SCR_CMDS || scr == SCR_PTUNE || scr == SCR_TLM) {
    if (millis() - lastChk > 100) {
      lastChk = millis();
      if (scr == SCR_TLM) {
        // footer status only: repaint the 16 px strip when the text changes
        static String sSt; static uint32_t sGen = 0;
        String st = tlmStatusStr();
        if (st != sSt || sGen != uiGen) {
          sSt = st; sGen = uiGen;
          tft.fillRect(0, SCREEN_H - 16, SCREEN_W, 16, TFT_BLACK);
          tft.setTextDatum(BL_DATUM);
          tft.setTextColor(COL_MUTED, TFT_BLACK);
          tft.drawString(st, 4, SCREEN_H - 2, 1);
        }
      } else if (scr == SCR_CMDS) {
        Telemetry s;
        tlmSnapshot(s);
        bool ready = mavReady();
        static uint32_t sAck = 0; static bool sArmed = false, sReady = false;
        static int sSel = -1; static char sMode[16] = {0};
        static uint16_t sAckCt = 0xFFFF; static uint32_t sTxOk = 0xFFFFFFFFu;
        bool diff = (s.ackMs != sAck) || (s.armed != sArmed) || (ready != sReady) ||
                    (cmdSel != sSel) || (strncmp(s.mode, sMode, 16) != 0) ||
                    (s.ackCount != sAckCt) || (mavTxOk != sTxOk);
        if (diff) {
          sAck = s.ackMs; sArmed = s.armed; sReady = ready; sSel = cmdSel;
          sAckCt = s.ackCount; sTxOk = mavTxOk;
          strncpy(sMode, s.mode, 16); sMode[15] = 0;
          drawCmds();
        }
      } else if (scr == SCR_PTUNE) {
        // Basic tuning: diff on the param-store generation and re-request any
        // table entry the vehicle hasn't answered yet
        bool ready = mavReady();
        static uint32_t sPg = 0; static bool sReady = false; static uint32_t lastReq = 0;
        uint32_t pg; tlmLock(); pg = paramStoreGen; tlmUnlock();
        if (ready && millis() - lastReq > 2000) {
          lastReq = millis();
          for (int i = 0; i < NPARAMS; i++)
            if (paramCacheIdx(PARAMS[i].id) < 0) mavRequestParam(PARAMS[i].id);
        }
        if (pg != sPg || ready != sReady) { sPg = pg; sReady = ready; drawParams(); }
      }
    }       // millis gate
  }         // screens check
  // The Meshtastic boot console: repaint (throttled) while the S3 mirrors its
  // log to us - per-line gating in drawMeshLog keeps a burst cheap.
  if (scr == SCR_MESHLOG) {
    static uint32_t sGen = 0, lastMs = 0;
    if ((mlogGen != sGen) && (uint32_t)(millis() - lastMs) > 150) {
      sGen = mlogGen; lastMs = millis();
      drawMeshLog(false);
    }
    // Never sit here forever.  The S3 switches the mirror off itself when the
    // sequence ends, but if the radio never answers (or `ready` is missed) this
    // still hands over instead of logging power status until the end of time.
    if (!strcmp(mshStage, "fail") || (uint32_t)(millis() - mshLogMs) > 45000u) {
      Serial1.println("ct62 mon off");
      mshStarted = true;
      mshLogoMs  = millis();
      goScreen(SCR_MESHLOGO);
    }
  }

  // The Meshtastic splash holds for a beat, then drops into the node list (tap
  // or hold skips it - see onLinkClick / onLinkBack).
  if (scr == SCR_MESHLOGO && (uint32_t)(millis() - mshLogoMs) > MSH_LOGO_MS)
    goScreen(SCR_MESH);

  // The alert banner is an overlay: it has to be visible on EVERY screen, not
  // just the HUD (which paints it inside drawHud).  Splash and MSC are skipped -
  // one is transient, the other owns the port.
  if (scr != SCR_HUD && scr != SCR_SPLASH && scr != SCR_MSC) alertOverlay();
}           // loop




