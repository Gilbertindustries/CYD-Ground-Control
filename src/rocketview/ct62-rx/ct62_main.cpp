// ==========================================================================
// HT-CT62 bring-up - blink   (ESP32-C3FN4 + SX1262)
//
// This is firmware for the CT62's OWN MCU - an ESP32-C3 - not for the S3.
// On GCSio the module is U1; its pads come out as:
//
//   pad  3.. 8  -> GPIO7, 6, 5, 4, 3, 2   (GPIO3..7 = SX1262 DIO1/BUSY/NRST/
//                                          MISO/MOSI, pad 8 = GPIO2 = LED)
//   pad  9      -> GPIO1   CT62 TX  -> S3 GPIO16 (RX)   }  app link
//   pad 10      -> GPIO0   CT62 RX  <- S3 GPIO15 (TX)   }
//   pad 11      -> EN (reset), held up by R2   -> header "ENC3"
//   pad 14..16  -> GPIO10, GPIO9, GPIO8        (SCK, BOOT, NSS)
//   pad 15      -> GPIO9  (boot strap)         -> header "BOOT_C1"
//   pad 17/18   -> GPIO18 / GPIO19 = USB D- / D+ -> header "USB1"
//   pad 19/20   -> GPIO20 / GPIO21 = UART0 RX/TX -> header "DEBUG1"
//
// D2 "MODEM" on GCSio is wired to pad 8: anode to the pin, cathode through
// R24 (220R) to GND -> ACTIVE HIGH.
//
// !! GPIO2 is an ESP32-C3 strapping pin and must read HIGH at boot.  The
// LED + R24 to GND loads it; if the chip will not start (or keeps dropping
// into the ROM downloader), lift R24 and retry.  That is also the quickest
// way to tell a strapping problem from a firmware problem.
//
// Two serial ports, deliberately separate:
//   GPIO20/21 = UART0 -> header "DEBUG1" = the local console (Serial0)
//   GPIO0/GPIO1        -> to the S3       = the app link     (Serial1)
// The ROM loader only listens on UART0 and USB, so flashing uses "USB1"
// (native USB) or "DEBUG1" (via a USB-serial adapter) - NOT the app link.
// Enter download mode by shorting "BOOT_C1" pin 1-2 (GPIO9 -> GND) then
// pulsing "ENC3" pin 1-2 (EN -> GND), or just run `ct62 boot` on the S3.
//
// App link protocol (115200 8N1, newline-terminated ASCII):
//   <- ping         -> pong
//   <- id           -> ct62 <ver> <model> <mac>
//   <- echo <txt>   -> echo <txt>
//   <- blink [n]    -> blink <n>          (1..20, default 3)
//   <- led on|off   -> led <on|off>
//   <- boot launcher -> ct62:booting launcher, then restart into the selector
//   -> ct62:hb      every 5 s, unprompted
// ==========================================================================

#include <Arduino.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>

#define PIN_LED      2          // pad 8 on the module (= D2 "MODEM" on GCSio)
#define LED_ON      HIGH
#define LED_OFF     LOW
#define BLINK_MS     500        // half period

#define CT62_FW_VER  "v0.2"
#define PIN_LINK_RX  0          // pad 10: <- S3 GPIO15 (its TX)
#define PIN_LINK_TX  1          // pad  9: -> S3 GPIO16 (its RX)
#define LINK_BAUD    115200
#define HEARTBEAT_MS 5000

// Both consoles get the same text: USB (pad 17/18 -> "USB1") and UART0
// (pad 19/20 -> "DEBUG1").  The USB write is skipped with no host attached.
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
// the app link to the S3 - see linkOut() below (kept for the reply path)

void setup() {
  Serial0.begin(115200);        // DEBUG1: UART0, GPIO20 RX / GPIO21 TX
  Serial.begin(115200);         // USB1:   USB-Serial-JTAG on GPIO18/19
  Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);   // -> S3
  delay(300);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LED_OFF);

  say("");
  say("=== HT-CT62 bring-up (ESP32-C3 + SX1262) ===");

  char b[128];
  snprintf(b, sizeof(b), "chip    %s  rev %d  %d core(s) @ %lu MHz",
           ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(),
           (unsigned long)getCpuFrequencyMhz());
  say(b);

  snprintf(b, sizeof(b), "flash   %u bytes   heap %u B",
           (unsigned)ESP.getFlashChipSize(), (unsigned)ESP.getFreeHeap());
  say(b);

  uint64_t mac = ESP.getEfuseMac();
  snprintf(b, sizeof(b), "efuse   %04X%08X   (C3 MAC base)",
           (unsigned)(uint16_t)(mac >> 32), (unsigned)(uint32_t)mac);
  say(b);

  snprintf(b, sizeof(b), "LED GPIO%d (pad 8, active HIGH)   link GPIO%d/%d @ %d 8N1",
           PIN_LED, PIN_LINK_RX, PIN_LINK_TX, LINK_BAUD);
  say(b);
  say("answering ping / id / echo / blink / led / boot launcher from the S3");
  say("if nothing blinks, check D2 / R24 and read the note in ct62_main.cpp");
}

// ==========================================================================
// app link - commands from the S3
// ==========================================================================
static bool     steady       = false;   // latched by `led on|off`
static bool     steadyOn     = false;
static bool     ledOn        = false;
static int      pulseLeft    = -1;      // -1 = keep blinking, else pulses remaining
static uint32_t nextToggleMs = 0;
static uint32_t lastHbMs     = 0;
static uint32_t s3Rx = 0, s3Tx = 0;

static void linkOut(const char *s) {
  Serial1.println(s);
  s3Tx++;
  sayf("S3> %s", s);
}

// Hand control back to the [SELECT APP] launcher (the `factory` partition).
// This is the one thing stock Meshtastic cannot do; rocketview owns ota_1 and
// simply points otadata back at factory and restarts, exactly like the
// launcher's own returnToSelector().  Does not return on success.
static void returnToSelector() {
  const esp_partition_t *fac =
      esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
  if (!fac) { linkOut("err no factory partition"); return; }
  linkOut("ct62:booting launcher");
  Serial1.flush();
  delay(100);
  if (esp_ota_set_boot_partition(fac) == ESP_OK) esp_restart();
  linkOut("err set_boot_partition failed");
}

static void handleLink(char *line) {
  s3Rx++;
  sayf("S3< %s", line);
  char r[112];

  // The S3 sends `boot <slot>`; accept and strip that prefix so the same verbs
  // work here as on the launcher.
  const char *a = line;
  if (!strncmp(a, "boot ", 5)) a += 5;
  while (*a == ' ') a++;
  if (!strcmp(a, "launcher") || !strcmp(a, "factory") || !strcmp(a, "selector")) {
    returnToSelector();     // restarts, or prints the error and returns
    return;
  }

  if      (!strcmp(a, "ping"))      linkOut("pong");
  else if (!strcmp(a, "id")) {
    uint64_t m = ESP.getEfuseMac();
    snprintf(r, sizeof(r), "ct62 %s %s %04X%08X", CT62_FW_VER, ESP.getChipModel(),
             (unsigned)(uint16_t)(m >> 32), (unsigned)(uint32_t)m);
    linkOut(r);
  }
  else if (!strncmp(a, "echo ", 5)) { snprintf(r, sizeof(r), "echo %s", a + 5); linkOut(r); }
  else if (!strncmp(a, "blink", 5)) {
    int n = atoi(a + 5);
    if (n < 1)  n = 3;
    if (n > 20) n = 20;
    steady = false; pulseLeft = n;                 // n pulses, then keep blinking
    snprintf(r, sizeof(r), "blink %d", n);
    linkOut(r);
  }
  else if (!strcmp(a, "led on"))    { steady = true; steadyOn = true;  linkOut("led on"); }
  else if (!strcmp(a, "led off"))   { steady = true; steadyOn = false; linkOut("led off"); }
  else                              { snprintf(r, sizeof(r), "err unknown:%s", a); linkOut(r); }
}

static void pollS3() {
  static char   line[96];
  static size_t len = 0;
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (c == '\n' || c == '\r') {
      if (len) { line[len] = 0; len = 0; handleLink(line); }
    } else if (len < sizeof(line) - 1) line[len++] = c;
    else len = 0;                                   // over-long: drop it
  }
}

void loop() {
  uint32_t now = millis();

  pollS3();

  // LED: steady when latched, otherwise a 1 Hz blink (pulseLeft counts acks)
  if (steady) {
    if (ledOn != steadyOn) { ledOn = steadyOn; digitalWrite(PIN_LED, ledOn ? LED_ON : LED_OFF); }
  } else if ((int32_t)(now - nextToggleMs) >= 0) {
    nextToggleMs = now + BLINK_MS;
    ledOn = !ledOn;
    digitalWrite(PIN_LED, ledOn ? LED_ON : LED_OFF);
    if (!ledOn && pulseLeft > 0 && --pulseLeft == 0) pulseLeft = -1;
  }

  // unprompted heartbeat so the S3 can see the C3 is alive without asking
  if (now - lastHbMs >= HEARTBEAT_MS) {
    lastHbMs = now;
    Serial1.println("ct62:hb");
    s3Tx++;
  }

  static uint32_t lastAliveMs = 0;
  if (now - lastAliveMs >= 1000) {
    lastAliveMs = now;
    sayf("alive %lu s   heap %u B   link %lu in / %lu out   S3 %s",
         (unsigned long)(now / 1000UL), (unsigned)ESP.getFreeHeap(),
         (unsigned long)s3Rx, (unsigned long)s3Tx, s3Rx ? "heard" : "silent");
  }
}

