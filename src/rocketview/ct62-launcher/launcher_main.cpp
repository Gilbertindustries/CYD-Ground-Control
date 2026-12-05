// ==========================================================================
// HT-CT62 app launcher / selector   (ESP32-C3FN4 + SX1262)
//
// This is firmware for the CT62's OWN MCU - an ESP32-C3 - and it owns the
// "factory" partition.  Its entire job is to pick which application boots:
//
//     [SELECT APP]  ->  meshtastic  OR  rocketview
//
//   ota_0 = meshtastic   the STOCK Heltec HT62 binary, never rebuilt
//                          firmware-heltec-ht62-esp32c3-sx1262-<ver>.bin
//   ota_1 = rocketview   built from src/rocketview/ct62-rx/
//   factory = this file  the selector
//
// Pad map is the same as ct62-rx/ct62_main.cpp:
//   pad  9  -> GPIO1   CT62 TX -> S3 GPIO16 (RX)   }  app link
//   pad 10  -> GPIO0   CT62 RX <- S3 GPIO15 (TX)   }
//   pad 8   -> GPIO2   D2 "MODEM" LED (active HIGH, strapping pin)
//   pad 19/20 -> GPIO20/21 = UART0  -> header "DEBUG1"  (Serial0)
//   pad 17/18 -> GPIO18/19 = USB    -> header "USB1"    (Serial)
//
// App-link protocol (115200 8N1, newline terminated ASCII), same shape as the
// ct62-rx firmware so every existing `ct62 ...` command still works:
//   <- ping / id / echo <t>      answered even while the menu is up
//   <- boot <slot>               boot that slot now      (slot = name or 1/2)
//   <- boot launcher             come back here later (sets otadata -> factory)
//   <- menu / status             reprint / report
//   -> ct62:menu <name=present>  the menu, one line, so the CYD can show it
//   -> ct62:booting <slot>       immediately before the handoff
//   -> ct62:hb                   heartbeat every 5 s
//
// HOW TO GET BACK  (see readme.txt - this is the important part)
//   A freshly flashed chip boots factory (otadata empty) so the menu appears.
//   rocketview returns to the menu for free - it is our code, it just calls
//   returnToSelector().  A STOCK meshtastic CANNOT come back: its image
//   confirms itself at startup (it links esp_ota_get_state_partition and
//   esp_ota_mark_app_valid_cancel_rollback and does not define
//   verifyRollbackLater), so otadata says VALID and the boot loader never rolls
//   back.  The S3 cannot reach the C3's flash to fix that either - the ROM
//   loader only listens on UART0 and USB, never on this app link.  So leaving
//   meshtastic means one of: a patched+rebuilt meshtastic, a USB reflash, or
//   two jumper wires to the C3's DEBUG1 header.
// ==========================================================================

#include <Arduino.h>
#include <Preferences.h>
#include <nvs_flash.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_app_desc.h>
#include <stdarg.h>

#define CT62_LAUNCHER_VER "v0.1"

#define PIN_LED          2          // pad 8 = D2 "MODEM" on GCSio
#define LED_ON         HIGH
#define LED_OFF         LOW
#define PIN_LINK_RX      0          // pad 10: <- S3 GPIO15 (its TX)
#define PIN_LINK_TX      1          // pad  9: -> S3 GPIO16 (its RX)
#define LINK_BAUD    115200
#define HEARTBEAT_MS  5000
#define MENU_TIMEOUT_MS  8000       // 0 = wait forever
#define MENU_TICK_MS      250

// --------------------------------------------------------------------------
// logging - both consoles get the same text.  The USB write is skipped when
// no host is attached, so the launcher still runs headless on a bare module.
// --------------------------------------------------------------------------
static void say(const char *s) {
  if (Serial) Serial.println(s);
  Serial0.println(s);
}
static void sayf(const char *fmt, ...) {
  char b[192];
  va_list ap; va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  say(b);
}
static void linkOut(const char *s) { Serial1.println(s); }
static void linkOutf(const char *fmt, ...) {
  char b[160];
  va_list ap; va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  linkOut(b);
}

// --------------------------------------------------------------------------
// the two application slots, in menu order
// --------------------------------------------------------------------------
struct Slot {
  const char *name;
  esp_partition_subtype_t subtype;
};
static const Slot SLOTS[2] = {
  { "meshtastic", ESP_PARTITION_SUBTYPE_APP_OTA_0 },
  { "rocketview", ESP_PARTITION_SUBTYPE_APP_OTA_1 },
};
#define NSLOT      2
#define SLOT_DEFAULT 1              // rocketview = the safe default

static const esp_partition_t *slotPart(int i) {
  if (i < 0 || i >= NSLOT) return NULL;
  return esp_partition_find_first(ESP_PARTITION_TYPE_APP, SLOTS[i].subtype, NULL);
}
static const esp_partition_t *factoryPart() {
  return esp_partition_find_first(ESP_PARTITION_TYPE_APP,
                                  ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
}

// An app image always starts with 0xE9 (ESP image magic).  This is how the menu
// knows a slot is empty rather than showing a stale otadata state.
static bool slotHasApp(const esp_partition_t *p) {
  if (!p) return false;
  uint8_t m = 0;
  if (esp_partition_read(p, 0, &m, 1) != ESP_OK) return false;
  return m == 0xE9;
}

static const char *stateName(const esp_partition_t *p) {
  static char b[24];
  esp_ota_img_states_t st;
  if (!p) return "absent";
  if (esp_ota_get_state_partition(p, &st) != ESP_OK) return "-";
  switch (st) {
    case ESP_OTA_IMG_NEW:            return "NEW";
    case ESP_OTA_IMG_PENDING_VERIFY: return "PENDING";
    case ESP_OTA_IMG_VALID:          return "VALID";
    case ESP_OTA_IMG_INVALID:        return "INVALID";
    case ESP_OTA_IMG_ABORTED:        return "ABORTED";
    case ESP_OTA_IMG_UNDEFINED:      return "undef";
    default: break;
  }
  snprintf(b, sizeof(b), "%d", (int)st);
  return b;
}

// case-insensitive "does s begin with p"
static bool ieqPrefix(const char *s, const char *p) {
  for (; *p; ++s, ++p) {
    char a = *s, b = *p;
    if (a >= 'A' && a <= 'Z') a = (char)(a + 32);
    if (b >= 'A' && b <= 'Z') b = (char)(b + 32);
    if (a != b) return false;
  }
  return true;
}

// --------------------------------------------------------------------------
// the remembered choice.  It lives in our own namespace inside the nvs
// partition - the SAME nvs Meshtastic keeps its config in, so this code never
// erases it (it only ever creates a small "ct62boot" namespace of its own).
// --------------------------------------------------------------------------
static Preferences prefs;
static bool prefsOk = false;

static void prefsBegin() {
  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    sayf("nvs: %s - leaving it alone (Meshtastic stores its config there too)",
         esp_err_to_name(e));
    return;
  }
  prefsOk = prefs.begin("ct62boot", false);
  if (!prefsOk) say("nvs: could not open the 'ct62boot' namespace");
}
static int rememberedSlot() {
  if (!prefsOk) return SLOT_DEFAULT;
  int i = prefs.getInt("last", -1);
  return (i >= 0 && i < NSLOT) ? i : SLOT_DEFAULT;
}
static void rememberSlot(int i) { if (prefsOk) prefs.putInt("last", i); }

static int slotByName(const char *s) {
  if (!*s) return -1;
  if (s[0] >= '1' && s[0] <= '9' && !s[1]) return s[0] - '1';
  if (ieqPrefix(s, "launcher") || ieqPrefix(s, "factory") || ieqPrefix(s, "selector")) return -2;
  for (int i = 0; i < NSLOT; i++)
    if (ieqPrefix(s, SLOTS[i].name)) return i;          // "mesh" / "rock" both work
  return -1;
}

// --------------------------------------------------------------------------
// the menu
// --------------------------------------------------------------------------
static bool runningFromFactory() {
  const esp_partition_t *run = esp_ota_get_running_partition();
  const esp_partition_t *fac = factoryPart();
  return run && fac && !strcmp(run->label, fac->label);
}

static void printMenu() {
  const esp_partition_t *run = esp_ota_get_running_partition();
  int ready = 0;
  say("");
  say("================================================================");
  say("    [SELECT APP]   ->   meshtastic   OR   rocketview");
  say("================================================================");
  for (int i = 0; i < NSLOT; i++) {
    const esp_partition_t *p = slotPart(i);
    if (!p) { sayf("  %d) %-11s missing from the partition table", i + 1, SLOTS[i].name); continue; }
    if (slotHasApp(p)) ready++;
    sayf("  %d) %-11s %-7s %4u KB   %-6s %s%s",
         i + 1, SLOTS[i].name, p->label, (unsigned)(p->size / 1024),
         slotHasApp(p) ? "ready" : "EMPTY", stateName(p),
         (i == rememberedSlot()) ? "   <- last" : "");
  }
  sayf("  running %s (launcher %s)   %d of %d slots ready",
       run ? run->label : "?", CT62_LAUNCHER_VER, ready, NSLOT);
  if (MENU_TIMEOUT_MS)
    sayf("  enter 1-%d or a name - 'menu' redraws, 'status' details, %u s to auto-boot",
         NSLOT, (unsigned)(MENU_TIMEOUT_MS / 1000));
  else
    sayf("  enter 1-%d or a name - 'menu' redraws, 'status' details", NSLOT);
}

// the same thing on one line, for the S3 / CYD to render
static void announceMenu() {
  const esp_partition_t *a = slotPart(0), *b = slotPart(1);
  linkOutf("ct62:menu meshtastic=%d rocketview=%d last=%s run=%s",
           (a && slotHasApp(a)) ? 1 : 0, (b && slotHasApp(b)) ? 1 : 0,
           SLOTS[rememberedSlot()].name,
           runningFromFactory() ? "launcher" : "app");
}

static void showStatus() {
  const esp_partition_t *run = esp_ota_get_running_partition();
  const esp_partition_t *fac = factoryPart();
  sayf("launcher %s   running '%s' @ 0x%06X   chip %s  flash %u B",
       CT62_LAUNCHER_VER, run ? run->label : "?", run ? (unsigned)run->address : 0,
       ESP.getChipModel(), (unsigned)ESP.getFlashChipSize());
  for (int i = 0; i < NSLOT; i++) {
    const esp_partition_t *p = slotPart(i);
    if (!p) { sayf("  %-11s : no partition", SLOTS[i].name); continue; }
    if (!slotHasApp(p)) {
      sayf("  %-11s : %s @ 0x%06X  %u KB  EMPTY", SLOTS[i].name, p->label,
           (unsigned)p->address, (unsigned)(p->size / 1024));
      continue;
    }
    esp_app_desc_t d;
    if (esp_ota_get_partition_description(p, &d) == ESP_OK)
      sayf("  %-11s : %s @ 0x%06X  %u KB  %s %s (%s %s)  state %s",
           SLOTS[i].name, p->label, (unsigned)p->address, (unsigned)(p->size / 1024),
           d.project_name, d.version, d.date, d.time, stateName(p));
    else
      sayf("  %-11s : %s @ 0x%06X  %u KB  app present  state %s",
           SLOTS[i].name, p->label, (unsigned)p->address,
           (unsigned)(p->size / 1024), stateName(p));
  }
  sayf("  factory     : %s @ 0x%06X  (this is the launcher)",
       fac ? fac->label : "?", fac ? (unsigned)fac->address : 0);
  sayf("  remembered  : %s   (auto-boot after %u s)",
       SLOTS[rememberedSlot()].name, (unsigned)(MENU_TIMEOUT_MS / 1000));
}

// --------------------------------------------------------------------------
// handoff
// --------------------------------------------------------------------------
static void bootSlotOrSay(int i) {
  const esp_partition_t *p = (i >= 0 && i < NSLOT) ? slotPart(i) : NULL;
  if (!p) { sayf("no such slot: %d", i + 1); return; }
  if (!slotHasApp(p)) {
    sayf("slot '%s' (%s) is EMPTY - nothing to boot.", SLOTS[i].name, p->label);
    say("  flash it first:");
    if (i == 0) say("    esptool write_flash 0x070000 firmware-heltec-ht62-esp32c3-sx1262-<ver>.bin");
    else        say("    pio run -e esp32-c3-ct62 -t upload");
    return;
  }
  rememberSlot(i);
  say("");
  sayf("booting '%s'  (%s @ 0x%06X, %u KB) ...", SLOTS[i].name, p->label,
       (unsigned)p->address, (unsigned)(p->size / 1024));
  say("  (a STOCK meshtastic cannot hand back - see readme.txt)");
  linkOutf("ct62:booting %s", SLOTS[i].name);
  if (Serial) Serial.flush();
  Serial0.flush();
  delay(150);                            // let the consoles and the S3 see it
  esp_err_t e = esp_ota_set_boot_partition(p);
  if (e != ESP_OK) { sayf("esp_ota_set_boot_partition(%s): %s", p->label, esp_err_to_name(e)); return; }
  esp_restart();
}

// our own apps call this to come back here; the console/link reaches it as
// `boot launcher`.  A stock meshtastic can never call it - see readme.txt.
static void returnToSelector() {
  const esp_partition_t *f = factoryPart();
  if (!f) { say("no factory (launcher) partition in the table"); return; }
  if (runningFromFactory()) { say("already in the launcher"); return; }
  say("returning to the launcher ...");
  linkOut("ct62:booting launcher");
  if (Serial) Serial.flush();
  Serial0.flush();
  delay(120);
  if (esp_ota_set_boot_partition(f) != ESP_OK) { say("esp_ota_set_boot_partition(factory) failed"); return; }
  esp_restart();
}

static void showHelp() {
  say("launcher commands (USB1 / DEBUG1 console and the S3 app link):");
  say("  1 | meshtastic     boot the stock meshtastic slot (ota_0)");
  say("  2 | rocketview     boot the rocketview slot      (ota_1)");
  say("  launcher           come back to this menu (our own apps can call it)");
  say("  menu | ?           redraw the menu and restart the timer");
  say("  status             partition table, app versions, otadata state");
  say("  ping | id | echo   answered even while the menu is up");
}

// --------------------------------------------------------------------------
// input.  One line buffer for the consoles (USB + UART0) and one for the app
// link, so the S3 can drive the menu as well as a human can.
// --------------------------------------------------------------------------
static int  gChoice = -1;          // a slot was picked (acted on from loop())
static bool gRedraw = false;       // 'menu' -> redraw + restart the timer
static bool gLeave  = false;       // 'launcher' -> hand back to the selector

static void handleLine(char *line, bool fromLink) {
  char *a = line;
  if (ieqPrefix(a, "boot ")) a += 5;                 // the S3 sends `boot meshtastic`
  while (*a == ' ') a++;
  if (!*a) return;
  sayf("%s> %s", fromLink ? "S3" : "in", a);

  if (!strcmp(a, "ping"))                    { linkOut("pong"); return; }
  if (!strcmp(a, "id")) {
    uint64_t m = ESP.getEfuseMac();
    linkOutf("ct62 %s launcher %s %04X%08X", CT62_LAUNCHER_VER, ESP.getChipModel(),
             (unsigned)(uint16_t)(m >> 32), (unsigned)(uint32_t)m);
    return;
  }
  if (!strncmp(a, "echo ", 5))               { linkOutf("echo %s", a + 5); return; }
  if (!strcmp(a, "menu") || !strcmp(a, "?")) { gRedraw = true; return; }
  if (!strcmp(a, "status"))                  { showStatus(); gRedraw = true; return; }
  if (!strcmp(a, "help"))                    { showHelp();   gRedraw = true; return; }
  if (!strcmp(a, "launcher") || !strcmp(a, "factory") || !strcmp(a, "selector")) {
    gLeave = true; return;
  }
  int i = slotByName(a);
  if (i >= 0) { gChoice = i; return; }
  sayf("'%s'?  try: 1|meshtastic   2|rocketview   launcher | menu | status | help", a);
}

static char   cbuf[64]; static size_t clen = 0;      // consoles (USB + UART0)
static char   lbuf[64]; static size_t llen = 0;      // app link

static void feed(char *buf, size_t &len, char c, bool fromLink) {
  if (c == '\n' || c == '\r') {
    if (len) { buf[len] = 0; len = 0; handleLine(buf, fromLink); }
    return;
  }
  if (c == 8 || c == 127) { if (len) len--; return; }        // backspace
  if (len < 63) buf[len++] = c;
}

static void pumpInputs() {
  while (Serial.available())  feed(cbuf, clen, (char)Serial.read(),  false);
  while (Serial0.available()) feed(cbuf, clen, (char)Serial0.read(), false);
  while (Serial1.available()) feed(lbuf, llen, (char)Serial1.read(), true);
}

// --------------------------------------------------------------------------
// housekeeping
// --------------------------------------------------------------------------
static void serviceLeds() {                 // slow blink = the launcher is up
  static uint32_t next = 0; static bool on = false;
  if ((int32_t)(millis() - next) >= 0) {
    next = millis() + 400;
    on = !on;
    digitalWrite(PIN_LED, on ? LED_ON : LED_OFF);
  }
}
static void serviceHeartbeat() {            // so `ct62 status` sees us sitting here
  static uint32_t last = 0;
  if (millis() - last >= HEARTBEAT_MS) { last = millis(); linkOut("ct62:hb"); }
}

// --------------------------------------------------------------------------
void setup() {
  Serial0.begin(115200);        // DEBUG1: UART0, GPIO20 RX / GPIO21 TX
  Serial.begin(115200);         // USB1:   USB-Serial-JTAG on GPIO18/19
  Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);   // -> S3
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LED_OFF);
  delay(300);

  prefsBegin();

  say("");
  say("=== HT-CT62 launcher " CT62_LAUNCHER_VER " - Meshtastic / RocketView selector ===");
  sayf("chip    %s  rev %d  %d core(s) @ %lu MHz",
       ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(),
       (unsigned long)getCpuFrequencyMhz());
  sayf("flash   %u bytes   heap %u B", (unsigned)ESP.getFlashChipSize(),
       (unsigned)ESP.getFreeHeap());
  const esp_partition_t *run = esp_ota_get_running_partition();
  sayf("running '%s' @ 0x%06X   link GPIO%d/%d @ %d 8N1",
       run ? run->label : "?", run ? (unsigned)run->address : 0,
       PIN_LINK_RX, PIN_LINK_TX, LINK_BAUD);
  if (!runningFromFactory())
    say("  (otadata is not pointing at factory - 'launcher' will bring us back)");
  linkOutf("ct62:ready launcher %s", CT62_LAUNCHER_VER);
}

void loop() {
  uint32_t t0 = millis();
  gChoice = -1; gRedraw = false; gLeave = false;
  printMenu();
  announceMenu();

  while (gChoice < 0 && !gLeave) {
    pumpInputs();
    if (gRedraw) { gRedraw = false; t0 = millis(); printMenu(); announceMenu(); }
    if (MENU_TIMEOUT_MS && (millis() - t0 >= MENU_TIMEOUT_MS)) {
      sayf("no choice in %u s - defaulting to '%s'",
           (unsigned)(MENU_TIMEOUT_MS / 1000), SLOTS[rememberedSlot()].name);
      gChoice = rememberedSlot();
    }
    serviceLeds();
    serviceHeartbeat();
    delay(20);
  }

  if (gLeave) { returnToSelector(); gLeave = false; return; }   // restarts, or says why not

  int c = gChoice; gChoice = -1;
  bootSlotOrSay(c);                        // restarts on success
  say("");
  say("staying in the launcher - pick again.");
  delay(400);
}
