// ==========================================================================
// CYD GCS - RP2040 input controller
//
// Reads a rotary encoder + 3 buttons and forwards debounced events to the
// CYD (ESP32) over UART. Protocol: src/input_link.h
//
// Default wiring (all switches to GND, internal pull-ups enabled):
//   GP0  TX  > CYD GPIO22 (RX)
//   GP1  RX  <- CYD GPIO27 (TX)
//   GP2  encoder A (CLK)
//   GP3  encoder B (DT)
//   GP4  encoder push switch (SW)
//   GP5  button 1 (BACK)
//   GP6  button 2 (SCAN)
//   GP7  button 3 (SORT)
//   GP25 onboard LED blinks on every event (set PIN_LED -1 if none)
// ==========================================================================

#include <Arduino.h>
#include "input_link.h"

// ---------------- wiring ----------------------------------------------------
constexpr uint8_t PIN_ENC_A  = 2;
constexpr uint8_t PIN_ENC_B  = 3;
constexpr uint8_t PIN_ENC_SW = 4;
constexpr uint8_t PIN_BTN1   = 5;
constexpr uint8_t PIN_BTN2   = 6;
constexpr uint8_t PIN_BTN3   = 7;

#ifndef PIN_LED                // Pico / Pico H have GP25; Pico W: set to -1
#define PIN_LED 25
#endif

// ---------------- tuning ----------------------------------------------------
#define ENC_INVERT 0                     // 1 = rotation direction feels backwards
constexpr uint32_t ENC_DEBOUNCE_US = 1500;
constexpr uint32_t BTN_DEBOUNCE_MS = 25;
constexpr uint32_t HEARTBEAT_MS    = 1000;

// quadrature decode: index = (prev_state << 2) | cur_state, state = (A<<1)|B
static const int8_t ENC_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

volatile int32_t encAccum   = 0;
volatile uint8_t encPrev    = 0;
volatile uint32_t encLastUs = 0;

static void encoderISR() {
  uint8_t cur = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  uint32_t now = micros();
  if (cur == encPrev) return;
  if (now - encLastUs < ENC_DEBOUNCE_US) {   // contact bounce: swallow, resync
    encPrev = cur;
    encLastUs = now;
    return;
  }
  int8_t d = ENC_TABLE[(encPrev << 2) | cur];
  encPrev = cur;
  encLastUs = now;
  if (d) encAccum += d;
}

static void ledBlink() {
#if PIN_LED >= 0
  digitalWrite(PIN_LED, !digitalRead(PIN_LED));
#endif
}

static void sendLine(const char *s) {
  Serial1.println(s);
  if (Serial) Serial.println(s);   // USB debug mirror, only when connected
  ledBlink();
}

// ---------------- buttons ----------------------------------------------------
struct Button {
  uint8_t pin;
  const char *msg;   // sent on press
  bool rawPrev;
  bool stable;
  uint32_t tChange;
};

static Button btns[] = {
  { PIN_ENC_SW, "S",   true, true, 0 },
  { PIN_BTN1,   "B:1", true, true, 0 },
  { PIN_BTN2,   "B:2", true, true, 0 },
  { PIN_BTN3,   "B:3", true, true, 0 },
};

static void pollButtons() {
  uint32_t now = millis();
  for (Button &b : btns) {
    bool raw = digitalRead(b.pin);          // HIGH = released (pull-up)
    if (raw != b.rawPrev) { b.rawPrev = raw; b.tChange = now; }
    if (raw != b.stable && now - b.tChange >= BTN_DEBOUNCE_MS) {
      b.stable = raw;
      if (raw == LOW) sendLine(b.msg);      // press events only
    }
  }
}

static void flushEncoder() {
  noInterrupts();
  int32_t d = encAccum;
  encAccum = 0;
  interrupts();
  if (!d) return;
#if ENC_INVERT
  d = -d;
#endif
  char buf[16];
  snprintf(buf, sizeof(buf), "E:%ld", (long)d);
  sendLine(buf);
}

static uint32_t lastHb = 0;

void setup() {
  // Serial1 = UART0 on GP0(TX)/GP1(RX); Serial = USB CDC debug
  Serial.begin(115200);
  Serial1.begin(INPUT_LINK_BAUD);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  pinMode(PIN_BTN1, INPUT_PULLUP);
  pinMode(PIN_BTN2, INPUT_PULLUP);
  pinMode(PIN_BTN3, INPUT_PULLUP);
#if PIN_LED >= 0
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
#endif

  encPrev = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  for (Button &b : btns) b.rawPrev = b.stable = digitalRead(b.pin);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderISR, CHANGE);

  sendLine("PICO:BOOT");
}

void loop() {
  flushEncoder();
  pollButtons();

  // anything received from the CYD: blink + mirror (verifies CYD to Pico)
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (Serial) Serial.print(c);
    ledBlink();
  }

  uint32_t now = millis();
  if (now - lastHb >= HEARTBEAT_MS) {
    lastHb = now;
    sendLine("HB");
  }
}