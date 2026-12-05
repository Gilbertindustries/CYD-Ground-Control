// ==========================================================================
// GCSio - ESP32-S3 I/O controller   (replaces the RP2040 "Pico")
//
// Reads the rotary encoder + push switch, watches the battery (INA219, ADC
// fallback) and the charger, drives the LED outputs and reports everything to
// the CYD over UART.  Protocol: src/input_link.h (the active dialect the CYD
// on the other end already parses).  Structure follows src/pico_main.cpp.
//
// Hardware: hardware/GCSio.net - U7 = ESP32-S3-WROOM-1.  The netlist's U7 pin
// numbers ARE the module's physical pin numbers, so GPIO == WROOM pinout:
//   GPIO17 TX1 -> CYD RX    header "UART3" 3.3V  <-- the input link
//   GPIO18 RX1 <- CYD TX    header "UART3" 3.3V
//   GPIO39 TX3 -> GPS RX    header "UART2" 5V    9600 8N1 NMEA
//   GPIO40 RX3 <- GPS TX    header "UART2" 5V
//   GPIO21 encoder A (CLK)  GPIO1 encoder B (DT)  GPIO2 encoder SW (KEY)
//   GPIO13 SW2 button (10k pull-up, switch to GND)
//   GPIO48 -> R32 -> "LED1" connector    (net is /LED2 -- the net names and
//   GPIO47 -> R5  -> "LED2" connector     the connector labels are swapped)
//   GPIO12 -> D4 "TEST" LED, blinks on every event
//   GPIO4  battery ADC behind R9 27k / R11 100k -> Vbat = Vsense * 1.27
//   GPIO8/9 I2C: INA219 @0x40 (R4 0.1R shunt), 24LC256 EEPROM, BARO1 header
//   GPIO6  charger U5 /CHRG - open-drain, LOW while charging (inverted!)
//   GPIO5  charger U5 PROG / GPIO41 charger U9 PROG (10k -> ~100 mA each)
//   GPIO10 5V/USB present (R14 10k / R15 15k)   GPIO11 5V rail enable
//   GPIO14 buzzer (R28 100R) - fitted but not part of the CYD protocol
//   GPIO19/20 -> J1 USB header = Serial  (the verbose debug console)
//   GPIO43/44 UART0 -> "DEBUG2" header = Serial0  (same log, plus 'help')
//   GPIO15 TX / GPIO16 RX -> U1 HT-CT62 app link (its GPIO0 RX / GPIO1 TX)
//   GPIO38 -> U1 EN  (reset, active low, held up by R2) -> header "ENC3"
//   GPIO7  -> U1 GPIO9 / BOOT (low = ROM downloader)    -> header "BOOT_C1"
//
// Hardware notes:
//   * the LTC4054 /CHRG output is ACTIVE LOW; pico_fw.py read the equivalent
//     (RP2040) signal active-high, which would show the charge bolt backwards
//   * /enable5V (GPIO11) drives Q4 -> Q5 and MUST be HIGH or the switched +5V
//     rail (5VOUT1 / UART2.1 / USB1.1 / D3) never comes up.  R16 (0R across Q5)
//     is an optional bypass jumper and is NOT fitted, so the switch is real.
//   * Q5 therefore switches the whole +5V load, which makes it the stimulus for
//     the battery internal-resistance (DCIR) measurement -- see measureDcir().
// little human note here, im super smart for using 2 linear chagers that get stupid hot and reflow themselves off the pcb *cough cough * 
// WHATEVER THE AI SAYS ABOUT 5V BEING shorted is wrong r16 is a jumper 
// 
// NB the S3 and the boost are powered from the boost output *ahead* of Q5, so
// switching +5V never browns out this MCU.  Anything hung off 5VOUT1 (the CYD,
// typically) WILL power-cycle, so read the DCIR note further down.
// ==========================================================================

#include <Arduino.h>
#include <Wire.h>
#include "esp_system.h"          // esp_reset_reason()
#include "esp_attr.h"            // RTC_NOINIT_ATTR (the crash counter)
#include "esp_rom_sys.h"         // esp_rom_install_channel_putc (crash-log tee)
#include "esp32-hal-bt.h"        // btStop() (header is guarded by SOC_BT_SUPPORTED)
#include "driver/gpio.h"
#include "input_link.h"

// ---------------- pin map (GCSio) ------------------------------------------
#define PIN_ENC_A      21
#define PIN_ENC_B       1
#define PIN_ENC_SW      2
#define PIN_SW2        13
#define PIN_LED1       48      // "LED1" connector (net /LED2)
#define PIN_LED2       47      // "LED2" connector (net /LED1)
#define PIN_LED_STAT   12      // D4 "TEST"
#define PIN_BUZZ       14
#define PIN_VBAT_ADC    4
#define PIN_CHRG        6      // LTC4054 /CHRG - active LOW
#define PIN_USB_IN     10
#define PIN_EN_5V      11

#define LINK_TX        17      // -> CYD RX   (header UART3)
#define LINK_RX        18      // <- CYD TX   (header UART3)
#define GPS_TX         39      // -> GPS RX   (header "UART2" 5V)
#define GPS_RX         40      // <- GPS TX   (header "UART2" 5V)
#define GPS_BAUD     9600

// U1 HT-CT62 app link.  On the module: pad 10 = GPIO0 (its RX), pad 9 = GPIO1
// (its TX), so the S3 talks to it over its own UART, not the C3's UART0.
#define C3_TX          15      // -> C3 GPIO0 / pad 10
#define C3_RX          16      // <- C3 GPIO1 / pad  9
#define C3_BAUD    115200
#define PIN_C3_BOOT     7      // -> C3 GPIO9 (low = ROM downloader)
#define PIN_C3_EN      38      // -> C3 EN    (low = reset)

// ---- `ct62 mesh` rail guard (see cmdC3) ------------------------------------
// Booting Meshtastic brings up the SX1262 and its first TX bursts pull hard on
// the pack; on this board's rail (bypassed 5V switch + the LTC4054 chargers)
// that can sag the S3's own supply until it browns out - the "mesh takes ages
// and the board locks up" symptom.  `mesh` watches the battery while the radio
// comes up and pulls the C3 straight back into reset if the rail is collapsing.
#define MESH_GUARD_MS    12000  // watch this long after booting Meshtastic
#define MESH_SAG_MV        400  // trip if Vb falls this far below the baseline
#define MESH_MIN_MV       2900  // ...or below this absolute floor (1S Li-ion)
#define MESH_POLL_MS        50  // battery sample period during the guard

// ---- UART allocation --------------------------------------------------------
//   UART0 / Serial0 -> the DEBUG2 console    (GPIO43/44)
//   UART1 / Serial1 -> the CYD link          (GPIO18 RX / GPIO17 TX)
//   UART2 / Serial2 -> the HT-CT62 app link  (GPIO16 RX / GPIO15 TX)
//   bit-banged RX   -> the GPS               (GPIO40 RX / GPIO39 TX)
//
// The S3 has only THREE hardware UARTs and this board wants four ports, so the
// GPS does NOT get one - it gets a software receiver instead (see the GPS note
// further down).  So the CT62 keeps real hardware on 15/16 and the GPS and the
// CT62 share neither a peripheral nor a pin.
// OFF at boot, deliberately.  The receiver needs no hardware UART, so `gps on`
// starts it whenever you like and `gps off` stops it again - and keeping it off
// during startup means a misbehaving GPS line (or a module at the wrong baud)
// can never interfere with the board coming up.
#define GCSIO_GPS       0
//
// The GPS header is 5V straight off the switched rail (Q5 / /enable5V), so
// measureDcir() - which toggles that rail as its stimulus - POWER-CYCLES the
// GPS, and `pwr off` turns it off.  Expect no NMEA for several seconds after
// either; a GPS that looks dead right after boot is probably still rebooting.
// ---------------- tuning ----------------------------------------------------
#define ENC_INVERT_CW       0     // 1 = rotation direction feels backwards
// Quadrature transitions per detent, i.e. how many valid table steps make ONE
// click.  There are only two ways to get this wrong:
//   too HIGH -> the accumulator never reaches it and the encoder looks DEAD
//   too LOW  -> one click counts several times, i.e. "way too sensitive"
//   (1 = every single transition counts => 4 counts per click on an EC11)
//
// A mechanical detent can only ever produce 4 valid transitions - one full Gray
// cycle - so 4 is the natural value.  4 is right for the part fitted here.
//
// DO NOT REFLASH TO CHANGE THIS, it is settable at runtime:
//     enc detent 4        one click = 4 transitions
//     enc                 shows the current value and `trans`, the raw counter
// Measure it rather than guess: note `trans`, rotate exactly one detent, read it
// again - the increase IS this number.
#define ENC_DETENT          4
// A burst with no edge for this long is treated as an abandoned detent and the
// partial accumulator is dropped - otherwise a half-turned detent leaves encQuad
// at +/-2 and the NEXT click then needs two detents before it registers.
//
// There is deliberately NO time-based debounce filter here any more.  The decode
// table's zero entries already reject the double steps that contact bounce
// produces, and every constant we tried (1.5 ms, then 200 us) just discarded
// real edges and desynchronised the sequence.
#define ENC_STALL_US    50000

// ---------------- power: CPU clock + radios ----------------------------------
// The S3 is a glorified I/O expander here: no DSP, no crypto, no radio use.  At
// 40 MHz (the XTAL step) it still has several times the headroom this workload
// needs, and the idle draw drops with the core clock.
//   `cpu [mhz]`  retunes at runtime - 40/80/160/240, whatever the core accepts
//   `radio`      reports the radios and stops the BT controller if it is running
#define GCSIO_CPU_MHZ   40      // boot default; 0 = leave the bootloader's 240

// RADIOS: this firmware never calls WiFi.begin() or any BT API, so both radios
// are already idle - the controller is not started and the PHY is not brought
// up.  We deliberately do NOT call WiFi.mode(WIFI_OFF) either: on a WiFi driver
// that was never initialised that call can take it through the driver's start
// path just to switch it off, which costs power rather than saving it.  The
// strongest guarantee a radio is off is never having initialised it.
// For a hard, compile-time removal of both (which also frees flash and RAM) the
// answer is sdkconfig, not runtime calls.
#define BTN_DEBOUNCE_MS    25
#define LONG_PRESS_MS     600
#define ENC_WINDOW         20     // protocol window: past +/-20 -> rt_max/rt_min
#define HEARTBEAT_MS     1000
#define BAT_INTERVAL_MS  5000
#define GPS_STALE_MS     3000     // no GGA fix this long -> gps:nofix
#define PULSE_MS          150     // half-cycle time for one LED blink
#define SW2_AS_BACK         1     // SW2 -> "B:1" (CYD maps every B:n to back)
#define VBAT_RATIO       1.27f    // (R9 27k + R11 100k) / R11 100k
#define SHUNT_OHMS       0.10f    // R4

// ---------------- battery internal resistance (DCIR) ------------------------
// Stimulus = the Q5 +5V load switch (GPIO11).  A square-wave load step is what
// a DCIR measurement actually wants: the load is repeatable and the "off" half
// gives the resting voltage.  R = dVbat/dI, averaged over several steps.
#define DCIR_ENABLE         1
// 0 = do NOT probe automatically at boot.  The probe's whole method is to switch
// the Q5 +5V rail off and on repeatedly, which power-cycles everything on 5VOUT1
// (the CYD included) and any LED hanging off that rail, and it holds the main
// loop for several seconds while it settles and averages.  On a boot that reads
// as "the LED flashes briefly, then the board does nothing".
// It is a battery diagnostic, not something startup should depend on, so run it
// on demand: the `dcir` command, or hold SW2 for DCIR_SW2_HOLD_MS.
#define DCIR_AT_BOOT_MS     0     // was 4000 - see above
#define DCIR_PERIOD_MS      0     // 0 = never repeat on its own
#define DCIR_SW2_HOLD_MS 1500     // hold SW2 this long to measure (0 = disabled)
#define DCIR_CYCLES         4     // load steps to average
#define DCIR_SETTLE_MS    250     // settle after each step (the DCIR timebase)
#define DCIR_SAMPLES        2     // INA219 reads averaged per state
#define DCIR_MIN_DI_A    0.05f    // ignore steps smaller than this
#define INA_CFG_FAST     0x279F   // 32V, +/-320mV, 12-bit, continuous
#define INA_CFG_AVG      0x2B57   // same but 128-sample averaging (measuring)

// ---------------- logging ---------------------------------------------------
// Two consoles, same output: the J1 USB port (Serial = USB-Serial-JTAG on
// GPIO19/20) and the DEBUG2 UART header (Serial0 = UART0, GPIO43/44).
// The USB write is skipped when no host is attached, so a bare board never
// stalls on a full CDC FIFO.
#define GCSIO_FW_VER   "v0.1"
#define VERBOSE_MS     2000     // period of the verbose status line

static bool verbose = true;

// `ct62 mon on` mirrors THIS console to the CYD's Meshtastic log screen, so the
// boot sequence can be watched on the device instead of a PC terminal.  Never
// echo our own link traffic (the "TX  ..." line sendLine prints) or the mirror
// would feed back on itself.
static bool cydMon = false;

static void logLine(const char *s) {
  // Belt and braces.  Serial (HWCDC) is already set to a 0 ms TX timeout, but a
  // full USB ring buffer, or a host that opened the port and stopped draining
  // it, must never be able to wedge the firmware - so skip the USB copy when it
  // will not fit.  A dropped log line is always better than a frozen board.
  // The UART0 mirror still carries the line to the DEBUG2 header regardless.
  if (Serial) {
    const int need = (int)strlen(s) + 2;
    if (Serial.availableForWrite() >= need) Serial.println(s);
  }
  Serial0.println(s);                          // DEBUG2 header
  if (cydMon && strncmp(s, "TX  ", 4) != 0) {  // -> the CYD's Meshtastic log screen
    Serial1.print("log:");
    Serial1.println(s);
  }
}
#define LOGF(...) do { char _lb[192]; snprintf(_lb, sizeof(_lb), __VA_ARGS__); logLine(_lb); } while (0)

// ---------------- link ------------------------------------------------------
static void sendLine(const char *s) {
  Serial1.println(s);                          // to the CYD
  LOGF("TX  %s", s);                           // trace it on the console
  // NOTE: the D4 LED used to toggle here.  It is now a pure liveness heartbeat
  // driven from loop() (see pollAliveLed) so that its meaning is unambiguous:
  // blinking = the main loop is running, stopped = the firmware is wedged.
}

// ---------------- INA219 (same battery node as the ADC) ---------------------
static constexpr uint8_t INA_ADDR = 0x40;      // A0/A1 both to GND
static bool inaOk = false;

static bool inaRd16(uint8_t reg, int16_t &v) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)INA_ADDR, 2) != 2) return false;
  v = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}
static void inaWr16(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg); Wire.write((uint8_t)(v >> 8)); Wire.write((uint8_t)(v & 0xFF));
  Wire.endTransmission();
}
static bool inaInit() {
  inaWr16(0x00, 0x279F);      // 32V bus, +/-320mV PGA, 12-bit, shunt+bus cont.
  int16_t c = 0;
  if (!inaRd16(0x00, c)) return false;
  return (uint16_t)c == 0x279F;
}

// The INA219 senses Vbus at IN- (the far side of the 0.1R shunt), so
//   Vbat = Vbus + I*Rshunt = Vbus + Vshunt      (because Rshunt == 0.1R)
// Both battery numbers in one coherent read.  The ADC path is the GCSio
// divider; prefer the INA219 whenever it answers.
static bool inaRead(float &vbat, float &amps) {
  if (!inaOk) return false;
  int16_t bus = 0, sh = 0;
  if (!inaRd16(0x02, bus) || !inaRd16(0x01, sh)) return false;
  float vsh = (float)sh * 0.00001f;                        // 10 uV LSB
  vbat = (float)((uint16_t)bus >> 3) * 0.004f + vsh;       // put the shunt back
  amps = vsh / SHUNT_OHMS;
  return true;
}
static bool battVolts(float &v) {
  float a;
  if (inaRead(v, a) && v > 2.0f) return true;
  v = (analogReadMilliVolts(PIN_VBAT_ADC) / 1000.0f) * VBAT_RATIO;
  return v > 2.0f;
}
// ---------------- rotary encoder (quadrature, table decode) -----------------
// index = (prev_state << 2) | cur_state, state = (A << 1) | B
// Every VALID single step of the Gray sequence is +1 / -1; every double step
// (contact bounce, or a missed edge) is 0.
static const int8_t ENC_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};
static volatile int32_t  encAccum   = 0;
static volatile uint8_t  encPrev    = 0;
static volatile uint32_t encLastUs  = 0;
static volatile int16_t  encQuad    = 0;   // progress through the current detent
static volatile uint32_t encSteps   = 0;   // valid transitions since boot (for tuning)
// Runtime copy of ENC_DETENT so it can be tuned from the console (`enc detent N`)
// without a reflash.  Single int16 write, so the ISR can read it safely.
static volatile int16_t  encDetent  = ENC_DETENT;

// NOTE - this used to "debounce" by discarding any edge closer than 1.5 ms while
// still assigning encPrev = cur.  That silently dropped real edges AND moved the
// decoder's idea of the state past them, so the next transition was evaluated as
// a double step (which the table calls 0) or, worse, as the wrong sign.  The
// symptoms are exactly what you'd see: a count that bounces between two values
// instead of advancing, and a number of counts per detent that changes with how
// fast you turn.  Instead: count only table-valid transitions, and emit one step
// per full detent (ENC_DETENT of them) - exact at any rotation speed.
static void IRAM_ATTR encoderISR() {
  uint8_t cur = (uint8_t)((gpio_get_level((gpio_num_t)PIN_ENC_A) << 1) |
                           gpio_get_level((gpio_num_t)PIN_ENC_B));
  if (cur == encPrev) return;                    // nothing actually changed
  encLastUs = micros();
  int8_t d = ENC_TABLE[(encPrev << 2) | cur];
  encPrev = cur;
  if (!d) return;                                // bounce, or a missed edge
  encSteps++;                                    // raw count, for tuning ENC_DETENT
  encQuad += d;
  if      (encQuad >=  encDetent) { encQuad -= encDetent; encAccum += 1; }
  else if (encQuad <= -encDetent) { encQuad += encDetent; encAccum -= 1; }
}

// Absolute position with the +-20 window, exactly as the CYD expects it:
// rt:<n> tracks the running total, rt_max/rt_min let the CYD catch up in one
// step, and both sides reset to 0.  (linkPos mirrors the CYD's own linkPos.)
static int32_t linkPos = 0;
static void flushEncoder() {
  noInterrupts();
  int32_t d = encAccum; encAccum = 0;
  // if the burst stopped mid-detent, drop the partial: otherwise one click can
  // need two detents before it registers
  if (encQuad && (micros() - encLastUs) > ENC_STALL_US) encQuad = 0;
  interrupts();
  if (!d) return;
#if ENC_INVERT_CW
  d = -d;
#endif
  int32_t pos = linkPos + d;
  if (pos > ENC_WINDOW)       { linkPos = 0; sendLine("rt_max"); }
  else if (pos < -ENC_WINDOW) { linkPos = 0; sendLine("rt_min"); }
  else {
    char b[16];
    snprintf(b, sizeof(b), "rt:%ld", (long)pos);
    linkPos = pos;
    sendLine(b);
  }
}

// ---------------- encoder push switch: short click / long press -------------
static bool     btnRawPrev = true, btnStable = true, btnLongSent = false;
static uint32_t btnTChange = 0,  btnPressAt = 0;

static void pollEncoderButton() {
  uint32_t now = millis();
  bool raw = (gpio_get_level((gpio_num_t)PIN_ENC_SW) != 0);   // HIGH = released
  if (raw != btnRawPrev) { btnRawPrev = raw; btnTChange = now; }
  if (raw != btnStable && now - btnTChange >= BTN_DEBOUNCE_MS) {
    btnStable = raw;
    if (!raw) { btnPressAt = now; btnLongSent = false; }      // just pressed
    else if (!btnLongSent) { linkPos = 0; sendLine("rt_click"); }
  }
  if (!btnStable && !btnLongSent && now - btnPressAt >= LONG_PRESS_MS) {
    btnLongSent = true;
    linkPos = 0;
    sendLine("rt_long_click");
  }
}

// ---------------- SW2 (GPIO13) ----------------------------------------------
// The Pico had three extra buttons (B:1..3) that the CYD still maps to "back",
// so SW2 becomes that dedicated back button.
#if SW2_AS_BACK
static void measureDcir();                    // defined below
static bool     sw2RawPrev = true, sw2Stable = true, sw2HoldFired = false;
static uint32_t sw2TChange = 0, sw2PressAt = 0;
static void pollSw2() {
  uint32_t now = millis();
  bool raw = (gpio_get_level((gpio_num_t)PIN_SW2) != 0);
  if (raw != sw2RawPrev) { sw2RawPrev = raw; sw2TChange = now; }
  if (raw != sw2Stable && now - sw2TChange >= BTN_DEBOUNCE_MS) {
    sw2Stable = raw;
    if (!raw) { sw2PressAt = now; sw2HoldFired = false; linkPos = 0; sendLine("B:1"); }
  }
#if DCIR_ENABLE && DCIR_SW2_HOLD_MS
  // hold SW2 to run the DCIR probe (a service gesture - no console needed)
  if (!sw2Stable && !sw2HoldFired && now - sw2PressAt >= (uint32_t)DCIR_SW2_HOLD_MS) {
    sw2HoldFired = true;
    measureDcir();
  }
#endif
}
#else
static void pollSw2() {}
#endif

// ---------------- charger state + battery level -----------------------------
static bool lastCharging = false;

static void pollCharger() {
  bool charging = (gpio_get_level((gpio_num_t)PIN_CHRG) == 0);  // /CHRG = LOW
  if (charging != lastCharging) {
    lastCharging = charging;
    sendLine(charging ? "bat:charging_started" : "bat:charge_stopped");
  }
}
static void pollBattery() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (now - lastMs < BAT_INTERVAL_MS) return;
  lastMs = now;
  float v;
  if (!battVolts(v)) return;
  char b[24];
  snprintf(b, sizeof(b), "bat:%.2f", v);
  sendLine(b);
}

// ---------------- battery internal resistance (DCIR) ------------------------
// The Q5 +5V load switch (GPIO11) is the stimulus: switch the whole +5V load
// OFF, settle, read V/I; switch it ON, settle, read again.  R = dVbat/dI is the
// series resistance between the cell and the load node.
//
// Because inaRead() puts the 0.1R shunt drop back, R4 is NOT part of the answer
// -- but everything else in the path is:
//     R measured = cell(s) + FS8205A protection FETs + SW1 + wiring
// For two parallel 18650 that is ~100-160 mOhm, not the 15-25 mOhm of the bare
// cells, so treat it as a repeatable health/match figure, not a datasheet value.
// It also needs a real load on the switched rail: with nothing on 5VOUT1/USB1
// the step is only D3 plus leakage and the result is meaningless.
//
// CAVEAT: toggling +5V power-cycles whatever hangs off 5VOUT1 - including the
// CYD if that is how it is powered.  This MCU is unaffected (it runs from the
// boost output ahead of Q5), so the report still reaches the console.
static uint32_t dcirLastMs = 0;

static float dcirMeasure() {
  inaWr16(0x00, INA_CFG_AVG);                 // 128x averaging while measuring
  float sumDv = 0, sumDi = 0;
  int used = 0;
  for (int k = 0; k < DCIR_CYCLES; k++) {
    float v0 = 0, i0 = 0, v1 = 0, i1 = 0;
    digitalWrite(PIN_EN_5V, LOW);             // load OFF
    delay(DCIR_SETTLE_MS);
    for (int s = 0; s < DCIR_SAMPLES; s++) { float a, b; if (inaRead(a, b)) { v0 += a; i0 += b; } }
    digitalWrite(PIN_EN_5V, HIGH);            // load ON  <- the step
    delay(DCIR_SETTLE_MS);
    for (int s = 0; s < DCIR_SAMPLES; s++) { float a, b; if (inaRead(a, b)) { v1 += a; i1 += b; } }
    v0 /= DCIR_SAMPLES; i0 /= DCIR_SAMPLES;
    v1 /= DCIR_SAMPLES; i1 /= DCIR_SAMPLES;
    if ((i1 - i0) < DCIR_MIN_DI_A) continue;  // too small to resolve
    sumDv += (v0 - v1);
    sumDi += (i1 - i0);
    used++;
  }
  digitalWrite(PIN_EN_5V, HIGH);              // always leave the rail ON
  inaWr16(0x00, INA_CFG_FAST);
  dcirLastMs = millis();
  if (!used) return -1.0f;
  return (sumDv / sumDi);                     // DC offsets cancel in the ratio
}

static void measureDcir() {
#if DCIR_ENABLE
  if (!inaOk) { logLine("[DCIR] needs the INA219 (no ADC fallback)"); return; }
  // Charging does NOT invalidate the result.  The shunt only sees the LOAD
  // current, and a constant charger current cancels out of dV/dI:
  //   Vbat = OCV - (I_shunt - I_chg) * R_int  ->  dV/dI_shunt = R_int
  // It only skews once the LTC4054 leaves CC for the CV taper, so flag it.
  bool charging = lastCharging;
  LOGF("[DCIR] stepping the +5V load %d x %d ms%s...",
       DCIR_CYCLES, DCIR_SETTLE_MS, charging ? " (charging)" : "");
  float r = dcirMeasure();
  if (r < 0) {
    LOGF("[DCIR] no usable step (dI < %.0f mA) - is anything plugged into 5VOUT1 / USB1?",
         DCIR_MIN_DI_A * 1000.0f);
    return;
  }
  LOGF("[DCIR] R = %.0f mOhm  (cell(s) + FETs + SW1 + wiring)%s",
       r * 1000.0f, charging ? "  [while charging - CC assumed]" : "");
  char b[24];
  snprintf(b, sizeof(b), "res:%.0f", r * 1000.0f);
  sendLine(b);                                // "res:<mOhm>"; the CYD ignores it
#else
  logLine("[DCIR] disabled");
#endif
}

static void pollDcir() {
#if DCIR_ENABLE && DCIR_AT_BOOT_MS
  static bool bootDone = false;
  if (!bootDone && millis() > (uint32_t)DCIR_AT_BOOT_MS) { bootDone = true; measureDcir(); }
#endif
#if DCIR_ENABLE && DCIR_PERIOD_MS
  if (dcirLastMs && (millis() - dcirLastMs) > (uint32_t)DCIR_PERIOD_MS) measureDcir();
#endif
}
// ---------------- LEDs (connector "LED1" / "LED2") --------------------------
struct Led { uint8_t pin; uint8_t toggles; bool on; uint32_t next; };
static Led leds[2] = { { PIN_LED1, 0, false, 0 }, { PIN_LED2, 0, false, 0 } };

static void ledWrite(uint8_t i, bool on) {
  leds[i].on = on;
  digitalWrite(leds[i].pin, on ? HIGH : LOW);
}
static void startPulse(uint8_t i, int times) {
  leds[i].toggles = (uint8_t)(times * 2 - 1);      // ...ending off
  ledWrite(i, true);
  leds[i].next = millis() + PULSE_MS;
}
// Alive indicator.  Deliberately driven from loop() itself and NOT from
// sendLine(), so its meaning is unambiguous: blinking = the main loop is
// running, stopped = the firmware is wedged.  That separates "the firmware is
// dead" from "the console is silent" with no tooling and no assumptions.
static void pollAliveLed() {
  static uint32_t next = 0;
  static bool on = false;
  if ((int32_t)(millis() - next) < 0) return;
  next = millis() + 500;                       // 1 Hz
  on = !on;
  digitalWrite(PIN_LED_STAT, on ? HIGH : LOW);
}

static void updatePulses() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 2; i++) {
    Led &l = leds[i];
    while (l.toggles > 0 && (int32_t)(now - l.next) >= 0) {
      ledWrite(i, !l.on);
      l.toggles--;
      l.next = now + PULSE_MS;
    }
  }
}
static void ledSelfTest() {                        // once, at boot (blocking ok)
  for (uint8_t i = 0; i < 2; i++) {                // each in turn
    digitalWrite(leds[i].pin, HIGH); delay(150); digitalWrite(leds[i].pin, LOW);
  }
  for (int k = 0; k < 2; k++) {                    // both together, twice
    for (uint8_t i = 0; i < 2; i++) digitalWrite(leds[i].pin, HIGH);
    delay(150);
    for (uint8_t i = 0; i < 2; i++) digitalWrite(leds[i].pin, LOW);
    delay(250);
  }
  sendLine("led_test_ok");
}

// ---------------- GPS (NMEA GGA on the UART2 header, 9600) ------------------
static char     gpsBuf[256];
static size_t   gpsLen    = 0;
static char     lastGps[64] = "";
static uint32_t lastFixMs = 0;
static bool     fixSent   = false;
// ---------------- GPS: a BIT-BANGED receive UART -----------------------------
// The S3 has exactly three hardware UARTs and this board wants four ports, so the
// GPS does not get one - it gets a software receiver instead.  That is only
// reasonable because the requirements are trivial:
//   * RECEIVE ONLY - a GPS streams NMEA and we never configure it
//   * 9600 baud = 104 us per bit = ~4000 CPU cycles, even downclocked to 40 MHz
//
// So UART1 stays the CYD link (18/17) and UART2 stays the CT62 (16/15), and the
// GPS and the CT62 share NOTHING.  It also means the GPS needs no compile-time
// UART, so `gps on` / `gps off` can create and destroy it at runtime.
//
// How it works: a falling edge on GPS_RX (the module's TX) is the start bit.  The
// ISR wakes a sampler task, which samples the eight data bits at the middle of
// each bit period and pushes the byte into a ring buffer.  Further edges are
// ignored while a byte is in flight, so only genuine start bits trigger a sample.
#define SU_BIT_US   (1000000 / GPS_BAUD)

static SemaphoreHandle_t suWake = nullptr;
static volatile bool     suBusy = false;         // mid-byte: ignore more edges
static uint8_t           suRing[512];
static volatile uint16_t suHead = 0, suTail = 0;

static void IRAM_ATTR suStartISR() {
  if (suBusy) return;                            // a data edge, not a start bit
  suBusy = true;
  BaseType_t hpw = pdFALSE;
  if (suWake) xSemaphoreGiveFromISR(suWake, &hpw);
  if (hpw) portYIELD_FROM_ISR();
}

static void suTask(void *) {
  while (true) {
    if (xSemaphoreTake(suWake, portMAX_DELAY) != pdTRUE) continue;
    delayMicroseconds(SU_BIT_US + SU_BIT_US / 2);   // middle of data bit 0
    uint8_t b = 0;
    for (int i = 0; i < 8; i++) {
      b = (uint8_t)(b >> 1);
      if (gpio_get_level((gpio_num_t)GPS_RX)) b |= 0x80;
      delayMicroseconds(SU_BIT_US);
    }
    const uint16_t next = (uint16_t)((suHead + 1) % sizeof(suRing));
    if (next != suTail) { suRing[suHead] = b; suHead = next; }   // drop if full
    delayMicroseconds(SU_BIT_US);                   // let the STOP bit pass before
    suBusy = false;                                 // accepting another start bit
  }
}

// Present the receiver as a Stream so every existing GPS path - the NMEA parser
// and `gps raw` - works against it completely unchanged.
class SoftGpsRx : public Stream {
 public:
  int  available() override {
    return (int)((uint16_t)(suHead + sizeof(suRing) - suTail) % sizeof(suRing));
  }
  int  read() override {
    if (!available()) return -1;
    const uint8_t c = suRing[suTail];
    suTail = (uint16_t)((suTail + 1) % sizeof(suRing));
    return c;
  }
  int  peek() override { return available() ? suRing[suTail] : -1; }
  void flush() override {}
  size_t write(uint8_t) override { return 0; }
};
static SoftGpsRx softGps;
static Stream  *gpsStream = nullptr;

static void gpsOn() {
  if (gpsStream) { logLine("GPS already on"); return; }
  pinMode(GPS_RX, INPUT_PULLUP);                  // the module's TX into us
  pinMode(GPS_TX, INPUT_PULLUP);                  // hold the module's RX idle high;
                                                  // we never send, so never drive it
  if (!suWake) suWake = xSemaphoreCreateBinary();
  suHead = suTail = 0;
  suBusy = false;
  attachInterrupt(digitalPinToInterrupt(GPS_RX), suStartISR, FALLING);
  // CORE 0, not core 1.  The Arduino loopTask owns core 1 at priority 1, and
  // this task preempts it and busy-waits ~1 ms inside every byte - so on core 1
  // a noisy GPS line lets it starve the main loop completely, which presents as
  // "the board boots and then does nothing".  Core 0 is idle here because
  // neither radio is running, so this is also where it gets the best timing.
  xTaskCreatePinnedToCore(suTask, "softgps", 3072, nullptr, 2, nullptr, 0);
  gpsStream = &softGps;
  LOGF("GPS on a SOFTWARE uart now: listening on GPIO%d at %d baud "
       "(no hardware UART taken, CT62 keeps UART2)", GPS_RX, GPS_BAUD);
}
static void gpsOff() {
  if (!gpsStream) { logLine("GPS already off"); return; }
  detachInterrupt(digitalPinToInterrupt(GPS_RX));
  gpsStream = nullptr;
  suBusy = false;
  logLine("GPS receiver stopped");
}

static bool nmeaOk(const char *line) {
  const char *star = strrchr(line, '*');
  if (line[0] != '$' || !star || !star[1] || !star[2]) return false;
  uint8_t calc = 0;
  for (const char *p = line + 1; p < star; p++) calc ^= (uint8_t)*p;
  char hex[3] = { star[1], star[2], 0 };
  if (!isxdigit((int)hex[0]) || !isxdigit((int)hex[1])) return false;
  return calc == (uint8_t)strtol(hex, nullptr, 16);
}
// DDMM.MMMM (lat) / DDDMM.MMMM (lon) -> decimal degrees
static double ddmmToDeg(const char *s, char dir) {
  if (!s || !*s) return 0.0;
  double v = atof(s);
  int deg = (int)(v / 100.0);
  double d = deg + (v - deg * 100.0) / 60.0;
  return (dir == 'S' || dir == 'W') ? -d : d;
}
static void handleGga(char *line) {
  if (strncmp(line, "$GPGGA", 6) != 0 && strncmp(line, "$GNGGA", 6) != 0) return;
  if (!nmeaOk(line)) return;
  char *star = strrchr(line, '*');
  if (star) *star = 0;
  char *f[12];
  for (int i = 0; i < 12; i++) f[i] = nullptr;
  int nf = 0;
  for (char *p = line; p && nf < 12; ) { f[nf++] = p; p = strchr(p, ','); if (p) *p++ = 0; }
  if (nf < 10) return;
  if (!f[6] || !*f[6] || f[6][0] == '0') return;            // fix quality 0
  double la = ddmmToDeg(f[2], (f[3] && f[3][0]) ? f[3][0] : 'N');
  double lo = ddmmToDeg(f[4], (f[5] && f[5][0]) ? f[5][0] : 'E');
  const char *sats = (f[7] && *f[7]) ? f[7] : "0";
  const char *hdop = (f[8] && *f[8]) ? f[8] : "0.0";
  char msg[64];
  snprintf(msg, sizeof(msg), "gps:%.5f,%.5f,%s,%s", la, lo, sats, hdop);
  lastFixMs = millis();
  fixSent = true;
  if (strcmp(msg, lastGps) != 0) { strncpy(lastGps, msg, sizeof(lastGps) - 1); sendLine(msg); }
}
static void pollGps() {
  if (!gpsStream) return;                       // disabled: UART2 is the CT62
  while (gpsStream->available() > 0) {
    char c = (char)gpsStream->read();
    if (c == '\n' || c == '\r') {
      if (gpsLen) { gpsBuf[gpsLen] = 0; if (gpsBuf[0] == '$') handleGga(gpsBuf); gpsLen = 0; }
    } else if (c >= 32 && c < 127) {
      if (gpsLen < sizeof(gpsBuf) - 1) gpsBuf[gpsLen++] = c; else gpsLen = 0;
    }
  }
  if (fixSent && (millis() - lastFixMs) > GPS_STALE_MS) { fixSent = false; sendLine("gps:nofix"); }
}
// ==========================================================================
// U1 HT-CT62 (ESP32-C3 + SX1262) - app link, reset and boot
// --------------------------------------------------------------------------
// The S3 reaches the C3 over UART2 (GPIO16 RX / GPIO15 TX, 8N1) and can also
// pull its reset and boot straps.  Both straps are on headers too, so the
// firmware only saves you the jumper work:
//   GPIO38 -> EN   / header "ENC3"      (low = reset)
//   GPIO7  -> GPIO9 / header "BOOT_C1"  (low at reset = ROM downloader)
// The ROM loader listens on the C3's UART0 and USB, NOT on this link, so
// flashing still goes through "USB1" or "DEBUG1".
//
// Link protocol (see src/rocketview/ct62-rx/ct62_main.cpp):
//   -> ping / id / echo <t> / blink [n] / led on|off
//   <- pong / ct62 <ver> ... / echo <t> / blink <n> / led <on|off> / ct62:hb
// A patched Meshtastic (src/rocketview/meshtastic/MavCydLink.h) answers the
// same, plus `boot launcher` and `nodedb` / `nodes` (see cmdC3).
// ==========================================================================
static uint32_t c3LastRxMs = 0;      // 0 = never heard from the C3
static uint32_t c3Rx = 0, c3Tx = 0, c3Err = 0;
static bool     c3Mon = false;       // mirror C3 traffic on the console
static bool     c3Pong = false;
static bool     c3GotLine = false;
static char     c3LastLine[128] = "";
static bool     c3HeldHintShown = false;

static void c3Send(const char *s) {
  // EN low = the C3 is held in reset and will never answer.  Refuse the send and
  // say why (once per hold period) - saves a pointless several-hundred-ms wait.
  if (gpio_get_level((gpio_num_t)PIN_C3_EN) == 0) {
    if (!c3HeldHintShown) {
      logLine("C3 is HELD in reset - `ct62 on` (or `release`) to start it first");
      c3HeldHintShown = true;
    }
    return;
  }
  Serial2.println(s);
  c3Tx++;
  if (c3Mon) LOGF("C3> %s", s);
}

static void c3Handle(const char *line) {
  strncpy(c3LastLine, line, sizeof(c3LastLine) - 1);
  c3LastLine[sizeof(c3LastLine) - 1] = 0;
  c3GotLine = true;
  if      (!strcmp(line, "pong"))  c3Pong = true;
  else if (!strncmp(line, "err ", 4)) c3Err++;
  if (c3Mon) LOGF("C3< %s", line);
}

static void c3Pump() {
  static char   line[128];
  static size_t len = 0;
  // Budget the work: a peer that floods the link (e.g. Meshtastic's console,
  // which shares GPIO0/1) must never be able to starve the rest of loop().
  // Anything left unread stays in the UART FIFO and is taken on the next pass.
  int budget = 8;
  while (budget-- > 0 && Serial2.available() > 0) {
    char c = (char)Serial2.read();
    if (c == '\n' || c == '\r') {
      if (len) { line[len] = 0; len = 0; c3LastRxMs = millis(); c3Rx++; c3Handle(line); }
    } else if (len < sizeof(line) - 1) line[len++] = c;
    else len = 0;                                   // over-long: drop it
  }
}

// spin on c3Pump() until a line arrives (or ms elapses)
static bool c3WaitLine(uint32_t ms) {
  uint32_t end = millis() + ms;
  while ((int32_t)(millis() - end) < 0) {
    c3Pump();
    if (c3GotLine) return true;
    delay(1);
  }
  return c3GotLine;
}

// Wait up to ms for a line from the C3 that CONTAINS `needle` (case sensitive;
// our protocol lines are all lowercase).  Used to watch for a specific
// announcement - e.g. the launcher's `ct62:menu` - rather than just "any reply".
static bool c3WaitFor(const char *needle, uint32_t ms) {
  c3LastLine[0] = 0;                       // never match a stale line
  uint32_t end = millis() + ms;
  while ((int32_t)(millis() - end) < 0) {
    c3Pump();
    if (c3LastLine[0] && strstr(c3LastLine, needle)) return true;
    delay(1);
  }
  return false;
}

static void c3Status() {
  if (c3LastRxMs)
    LOGF("C3 link up - last line %.1f s ago   %lu in / %lu out / %lu err",
         (millis() - c3LastRxMs) / 1000.0f, (unsigned long)c3Rx,
         (unsigned long)c3Tx, (unsigned long)c3Err);
  else
    LOGF("C3 link: nothing heard yet   %lu in / %lu out / %lu err",
         (unsigned long)c3Rx, (unsigned long)c3Tx, (unsigned long)c3Err);
  LOGF("C3 EN (GPIO%d) %s   BOOT (GPIO%d) %s   monitor %s",
       PIN_C3_EN,  gpio_get_level((gpio_num_t)PIN_C3_EN)   ? "high" : "ASSERTED",
       PIN_C3_BOOT, gpio_get_level((gpio_num_t)PIN_C3_BOOT) ? "high" : "LOW",
       c3Mon ? "on" : "off");
}

static void c3Ping(int n) {
  if (n < 1)  n = 3;
  if (n > 20) n = 20;
  LOGF("C3 ping x%d ...", n);
  int ok = 0;
  for (int i = 0; i < n; i++) {
    c3GotLine = false; c3Pong = false;
    uint32_t t0 = micros();
    c3Send("ping");
    if (c3WaitLine(300) && c3Pong) {
      ok++;
      LOGF("  %d/%d pong   %.1f ms", i + 1, n, (micros() - t0) / 1000.0f);
    } else {
      LOGF("  %d/%d no reply", i + 1, n);
    }
    delay(40);
  }
  LOGF("C3 ping: %d/%d replied%s", ok, n,
       ok == n ? "  -- link OK" : (ok ? "  -- flaky" : "  -- no link, see `ct62 status`"));
}

// --------------------------------------------------------------------------
// `ct62 mesh` rail guard.  Watch the battery while the C3's radio comes up and,
// if the rail is collapsing, pull the C3 back into reset - dropping the load
// before it takes the S3 down with it.  Returns the lowest Vb seen (-1 = never
// got a reading); *tripped is set when the C3 was re-held.
// --------------------------------------------------------------------------
static float meshRailGuard(bool &tripped) {
  tripped = false;
  float base = 0, v = 0, vmin = -1.0f;
  for (int i = 0; i < 5; i++) {               // baseline = best of a few reads
    float t;
    if (battVolts(t) && t > base) base = t;
    delay(20);
  }
  uint32_t end     = millis() + MESH_GUARD_MS;
  uint32_t nextLog = millis() + 2000;         // progress, so the console shows life
  while ((int32_t)(millis() - end) < 0) {
    if (battVolts(v)) {
      if (vmin < 0 || v < vmin) vmin = v;
      bool sag   = (base > 0) && ((base - v) * 1000.0f > (float)MESH_SAG_MV);
      bool under = (v * 1000.0f < (float)MESH_MIN_MV);
      if (sag || under) {
        digitalWrite(PIN_C3_EN, LOW);         // hold the C3 -> stop the radio
        tripped = true;
        return vmin;
      }
      if ((int32_t)(millis() - nextLog) >= 0) {
        nextLog = millis() + 2000;
        LOGF("mesh: rail %.2f V (base %.2f, min %.2f) ...", v, base, vmin);
      }
    }
    delay(MESH_POLL_MS);
  }
  return vmin;
}

// --------------------------------------------------------------------------
// `ct62 proto` - exercise the Meshtastic PROTO api over the C3 app link.
// --------------------------------------------------------------------------
// The full Meshtastic client API now shares this UART with the ASCII text
// verbs, so the link carries framed protobuf as well.  The framing is
// Meshtastic's stream API (src/mesh/StreamAPI.h) - a 4-byte header then payload:
//     0x94 0xC3 <len hi> <len lo> <payload>      len = BE16, payload <= 512
// A host opens a session with ToRadio{ want_config_id } and the node then
// streams FromRadio packets back, the last of which echoes that id in
// config_complete_id.  This sends exactly that handshake and reports what comes
// back, so one console command proves the whole chain (wire + framing +
// PhoneAPI) with no phone and no PC in the loop.
//   ToRadio.want_config_id is field 3 -> tag 0x18 -> payload 18 01
//   FromRadio oneof: 3 my_info  4 node_info  5 config  6 log_record
//                    7 config_complete_id  8 rebooted  9 moduleConfig
//                   10 channel  11 queueStatus  13 metadata  17 deviceuiConfig
// --------------------------------------------------------------------------
// --------------------------------------------------------------------------
// Meshtastic HUD feed - the `msh:` lines the CYD's Meshtastic tab renders.
// --------------------------------------------------------------------------
// Kept short and ASCII (the CYD link reader is 256 B and splits on '|'):
//   msh:boot,<stage>              off|launcher|mesh|link|config|ready|fail
//   msh:info,<node>,<fw>,<n>      our node num (hex), firmware, nodedb count
//   msh:node,<num>,<short>,<snr>,<hop>,<fav>     one line per node
//   msh:end,<n>                   end of the node list
struct MshNode { uint32_t num; char name[7]; float snr; uint8_t hop, fav; };
static MshNode mshNodes[32];
static int     mshNodeCount = 0;
static char    mshFw[24]    = "";

static void mshBoot(const char *stage) {
  char b[40];
  snprintf(b, sizeof(b), "msh:boot,%s", stage);
  sendLine(b);
}

// the whole DB the CYD wants: info line, one node per line, then end
static void mshFlushDb(uint32_t myNum, unsigned dbCount) {
  char b[80];
  snprintf(b, sizeof(b), "msh:info,%08x,%s,%u", (unsigned)myNum, mshFw, dbCount);
  sendLine(b);
  for (int i = 0; i < mshNodeCount; i++) {
    snprintf(b, sizeof(b), "msh:node,%08x,%.6s,%.1f,%u,%u",
             (unsigned)mshNodes[i].num, mshNodes[i].name,
             mshNodes[i].snr, (unsigned)mshNodes[i].hop, (unsigned)mshNodes[i].fav);
    sendLine(b);
  }
  snprintf(b, sizeof(b), "msh:end,%d", mshNodeCount);
  sendLine(b);
}

// --- minimal protobuf field walkers (varint + length-delimited) -------------
static uint32_t pbVarint(const uint8_t *buf, int len, int &i) {
  uint32_t v = 0, shift = 0;
  while (i < len) {
    uint8_t c = buf[i++];
    v |= (uint32_t)(c & 0x7f) << shift;
    shift += 7;
    if (!(c & 0x80)) break;
  }
  return v;
}
static bool pbSkip(const uint8_t *buf, int len, int &i, uint8_t wire) {
  switch (wire) {
    case 0: pbVarint(buf, len, i); return true;
    case 1: i += 8; return i <= len;
    case 2: { uint32_t L = pbVarint(buf, len, i); i += (int)L; return i <= len; }
    case 5: i += 4; return i <= len;
    default: return false;
  }
}
static void pbString(const uint8_t *buf, int len, int &i, char *out, size_t cap) {
  uint32_t L = pbVarint(buf, len, i);
  size_t n = 0;
  if (i + (int)L <= len) {
    n = (L < cap - 1) ? L : cap - 1;
    memcpy(out, buf + i, n);
  }
  out[n] = 0;
  i += (int)L;
}
// a length-delimited field's payload starts just past its length varint; the
// caller has already consumed the tag at buf[0]
static int pbMsgStart(const uint8_t *buf, int len, int i) {
  while (i < len && (buf[i] & 0x80)) i++;
  return i + 1;
}

static const char *c3ProtoName(uint8_t f) {
  switch (f) {
    case 1:  return "id";
    case 2:  return "packet";
    case 3:  return "my_info";
    case 4:  return "node_info";
    case 5:  return "config";
    case 6:  return "log_record";
    case 7:  return "config_complete";
    case 8:  return "rebooted";
    case 9:  return "moduleConfig";
    case 10: return "channel";
    case 11: return "queueStatus";
    case 12: return "xmodem";
    case 13: return "metadata";
    case 14: return "mqttProxy";
    case 15: return "fileInfo";
    case 16: return "clientNotif";
    case 17: return "deviceuiConfig";
    case 18: return "lockdown";
    default: return "?";
  }
}

// One raw byte from the C3 link.  The proto path must NOT go through c3Pump():
// that one is line oriented and would eat the 0x94 0xC3 framing.
static int c3RawByte(uint8_t &b, uint32_t ms) {
  uint32_t end = millis() + ms;
  while ((int32_t)(millis() - end) < 0) {
    if (Serial2.available()) { b = (uint8_t)Serial2.read(); return 1; }
    delay(1);
  }
  return 0;
}

// Read one framed packet into buf.  Returns the payload length, -1 on timeout
// or a bad/short frame.  Resyncs on 0x94 0xC3, exactly like StreamAPI does.
static int c3ReadFrame(uint8_t *buf, size_t cap, uint32_t ms) {
  uint32_t end = millis() + ms, len = 0;
  int state = 0;                                   // 0=want 94  1=want C3  2=len_hi  3=len_lo
  while ((int32_t)(millis() - end) < 0) {
    uint8_t b;
    if (!c3RawByte(b, 100)) continue;              // short poll; keep the outer deadline
    switch (state) {
      case 0: if (b == 0x94) state = 1; break;
      case 1: state = (b == 0xC3) ? 2 : (b == 0x94 ? 1 : 0); break;
      case 2: len = (uint32_t)b << 8; state = 3; break;
      case 3:
        len |= b;
        if (len > 512 || len > cap) { state = 0; break; }   // bogus -> resync
        for (uint32_t i = 0; i < len; i++)
          if (!c3RawByte(buf[i], 400)) return -1;
        return (int)len;
    }
  }
  return -1;
}

static void c3Proto(uint32_t windowMs, bool listen) {
  while (Serial2.available()) Serial2.read();      // drop stale text bytes first

  mshNodeCount = 0;                                // start a fresh DB for the CYD
  mshFw[0] = 0;

  if (listen) {
    logLine("proto: LISTEN only - not sending the handshake");
  } else {
    logLine("proto: -> ToRadio.want_config_id=1   (frame 94 C3 00 02 18 01)");
    mshBoot("config");                             // CYD: reading config ...
    const uint8_t hello[6] = {0x94, 0xC3, 0x00, 0x02, 0x18, 0x01};
    Serial2.write(hello, sizeof(hello));
    Serial2.flush();
  }

  uint8_t  buf[512];
  int      nNode = 0, nChan = 0, nCfg = 0, nMod = 0, nLog = 0, nOther = 0, total = 0;
  bool     done = false, gotMy = false;
  uint32_t myNum = 0, ndbCount = 0;

  uint32_t end     = millis() + windowMs;
  uint32_t hardEnd = millis() + windowMs * 4;      // a log flood must not run forever
  while (!done && total < 400 &&
         (int32_t)(millis() - end) < 0 && (int32_t)(millis() - hardEnd) < 0) {
    int len = c3ReadFrame(buf, sizeof(buf), 300);
    if (len < 0) continue;
    if (len == 0) { logLine("proto< empty frame"); continue; }

    total++;
    end = millis() + windowMs;                     // re-arm while frames keep flowing

    const uint8_t field = buf[0] >> 3;
    LOGF("proto< %-16s len=%d", c3ProtoName(field), len);

    switch (field) {
      case 3: {                                    // my_info (MyNodeInfo)
        int i = pbMsgStart(buf, len, 1);           // skip the outer length varint
        while (i < len) {
          uint32_t tag = pbVarint(buf, len, i);
          uint8_t  wire = tag & 7;
          uint32_t fn   = tag >> 3;
          if (wire == 0) {
            uint32_t v = pbVarint(buf, len, i);
            if (fn == 1)  { myNum = v; gotMy = true; }    // my_node_num
            if (fn == 15) { ndbCount = v; }               // nodedb_count
          } else if (!pbSkip(buf, len, i, wire)) break;
        }
      } break;
      case 4: {                                    // node_info (NodeInfo) -> the CYD's list
        nNode++;
        if (mshNodeCount < 32) {
          MshNode &n = mshNodes[mshNodeCount];
          n.num = 0; n.name[0] = 0; n.snr = 0; n.hop = 0; n.fav = 0;
          int i = pbMsgStart(buf, len, 1);
          while (i < len) {
            uint32_t tag = pbVarint(buf, len, i);
            uint8_t  wire = tag & 7;
            uint32_t fn   = tag >> 3;
            if (wire == 0) {
              uint32_t v = pbVarint(buf, len, i);
              if (fn == 1)  n.num = v;                      // num
              if (fn == 9)  n.hop = (uint8_t)v;             // hops_away
              if (fn == 10) n.fav = (uint8_t)(v ? 1 : 0);   // is_favorite
            } else if (wire == 5 && fn == 4) {              // snr (float, fixed32 LE)
              if (i + 4 <= len) memcpy(&n.snr, buf + i, 4);
              i += 4;
            } else if (wire == 2 && fn == 2) {              // user sub-message
              uint32_t L = pbVarint(buf, len, i);
              int ue = i + (int)L;
              if (ue > len) break;
              int j = i;
              while (j < ue) {
                uint32_t ut = pbVarint(buf, ue, j);
                uint8_t  uw = ut & 7;
                uint32_t uf = ut >> 3;
                if (uw == 2 && uf == 3) pbString(buf, ue, j, n.name, sizeof(n.name));  // short_name
                else if (!pbSkip(buf, ue, j, uw)) break;
              }
              i = ue;
            } else if (!pbSkip(buf, len, i, wire)) break;
          }
          mshNodeCount++;
        }
      } break;
      case 5:  nCfg++;   break;
      case 6:  nLog++;   break;
      case 7:  done = true; break;
      case 9:  nMod++;   break;
      case 10: nChan++;  break;
      case 13: {                                   // metadata (DeviceMetadata)
        int i = pbMsgStart(buf, len, 1);
        while (i < len) {
          uint32_t tag = pbVarint(buf, len, i);
          uint8_t  wire = tag & 7;
          uint32_t fn   = tag >> 3;
          if (wire == 2 && fn == 1) pbString(buf, len, i, mshFw, sizeof(mshFw));  // firmware_version
          else if (!pbSkip(buf, len, i, wire)) break;
        }
      } break;
      default: nOther++; break;
    }
  }

  if (total == 0) {
    logLine("proto: NO frames came back - the proto path is not answering.");
    logLine("       check Meshtastic is running (`ct62 mesh`), the link is up");
    logLine("       (`ct62 ping`), and the image has the proto-on-Serial1 build.");
    if (!listen) mshBoot("fail");
    return;
  }
  LOGF("proto: %d frame(s)  my_info=%s my_node=0x%08X nodedb=%u  node=%d chan=%d cfg=%d mod=%d log=%d other=%d",
       total, gotMy ? "yes" : "no", (unsigned)myNum, (unsigned)ndbCount,
       nNode, nChan, nCfg, nMod, nLog, nOther);
  logLine(done ? "proto: COMPLETE (config_complete_id seen) - proto path OK"
               : "proto: window closed before config_complete_id - partial stream");
  // hand the CYD its Meshtastic tab: info line, the node list, then `end`.
  // nodedb_count is a hint - fall back to the node_info frames we actually saw.
  mshFlushDb(myNum, ndbCount ? (unsigned)ndbCount : (unsigned)nNode);
  if (!listen) mshBoot(done ? "ready" : "link");
}

// --------------------------------------------------------------------------
// The CYD's Meshtastic tab asks for the radio with a bare `msh` line.
// --------------------------------------------------------------------------
// Two things this has to get right:
//   * "let the CT62 boot" - the S3 holds the C3 in reset at power-up (the radio's
//     bring-up browns out the rail), so a request has to release it first.
//   * spam safety - a refresh is a whole proto handshake, and the CYD's refresh
//     is a button someone can hammer.  Repeats inside MIN are swallowed, so
//     neither the C3 link nor this console can be flooded into a crash.
static uint32_t c3MeshAt = 0;
#define C3_MESH_MIN_MS 3000

static void c3MeshRequest() {
  if (c3MeshAt && (uint32_t)(millis() - c3MeshAt) < C3_MESH_MIN_MS) return;   // too soon
  if (gpio_get_level((gpio_num_t)PIN_C3_EN) == 0) {          // held in reset: let it run
    digitalWrite(PIN_C3_BOOT, HIGH);                         // normal boot strap
    digitalWrite(PIN_C3_EN, HIGH);
    c3HeldHintShown = false;
    mshBoot("launcher");
    logLine("mesh: C3 was held in reset - releasing it to boot ...");
    delay(900);                                              // ROM -> bootloader -> app
  }
  c3MeshAt = millis();                                       // arm BEFORE the run
  c3Proto(4000, false);
}

static void cmdC3(const char *arg) {
  if (!*arg || !strcmp(arg, "status")) c3Status();
  else if (!strcmp(arg, "ping"))       c3Ping(3);
  else if (!strncmp(arg, "ping ", 5))  c3Ping(atoi(arg + 5));
  else if (!strcmp(arg, "id")) {
    c3GotLine = false;
    c3Send("id");
    if (c3WaitLine(500)) LOGF("C3 says: %s", c3LastLine);
    else logLine("C3: no answer to 'id'");
  }
  // ---- test the Meshtastic PROTO api on this link (see c3Proto) -----------
  // `ct62 proto [listen] [secs]` sends the want_config handshake and reports
  // the FromRadio stream.  `listen` skips the handshake and only reports.
  else if (!strncmp(arg, "proto", 5)) {
    const char *a = arg + 5;
    while (*a == ' ') a++;
    bool listen = false;
    if (!strncmp(a, "listen", 6)) { listen = true; a += 6; while (*a == ' ') a++; }
    uint32_t secs = (*a) ? (uint32_t)atoi(a) : 6;
    if (secs < 1)  secs = 1;
    if (secs > 60) secs = 60;
    LOGF("C3 proto test%s - window %us", listen ? " (listen only)" : "", (unsigned)secs);
    c3Proto(secs * 1000, listen);
  }
  else if (!strncmp(arg, "raw ", 4)) {
    c3GotLine = false;
    c3Send(arg + 4);
    if (c3WaitLine(500)) LOGF("C3< %s", c3LastLine);
    else logLine("C3: no reply within 500 ms");
  }
  // ---- pull the mesh node DB (needs the MavCydLink.h patch) ----------------
  // Sends `nodedb`; a patched Meshtastic answers `nodedb <n>`, one `node ...`
  // line per node, then `nodedb end`.  A STOCK image simply ignores it (no
  // reply).  Every line is relayed as it arrives and the timeout re-arms per
  // line, so only a real gap ends the dump.
  else if (!strcmp(arg, "nodedb") || !strcmp(arg, "nodes")) {
    logLine("C3 -> mesh node DB (patched meshtastic only) ...");
    c3GotLine = false;
    c3Send("nodedb");
    int      got   = 0;
    uint32_t quiet = millis() + 1500;          // first line must arrive soon
    while ((int32_t)(millis() - quiet) < 0) {
      c3Pump();
      if (c3GotLine) {
        c3GotLine = false;
        got++;
        LOGF("C3< %s", c3LastLine);
        if (!strcmp(c3LastLine, "nodedb end") || !strncmp(c3LastLine, "err ", 4))
          break;
        quiet = millis() + 1500;               // more to come - keep listening
      }
      delay(1);
    }
    if (!got) logLine("C3: no answer to 'nodedb' (stock meshtastic ignores it)");
    else      LOGF("C3: node DB dumped, %d line(s)", got);
  }
  else if (!strncmp(arg, "mon", 3)) {
    if      (!strcmp(arg + 3, " on"))  { c3Mon = true;  cydMon = true;  }
    else if (!strcmp(arg + 3, " off")) { c3Mon = false; cydMon = false; }
    else                               { c3Mon = !c3Mon; cydMon = c3Mon; }
    LOGF("C3 + console mirroring %s", c3Mon ? "ON" : "OFF");
  }
  else if (!strcmp(arg, "reset")) {
    digitalWrite(PIN_C3_BOOT, HIGH);                 // normal boot
    digitalWrite(PIN_C3_EN, LOW);  delay(100);
    digitalWrite(PIN_C3_EN, HIGH);
    c3LastRxMs = 0;
    logLine("C3 reset released - running its firmware");
  }
  else if (!strcmp(arg, "boot")) {
    logLine("C3 -> ROM download mode (now flash it via USB1 or DEBUG1)");
    digitalWrite(PIN_C3_BOOT, LOW);                  // GPIO9 low
    delay(20);
    digitalWrite(PIN_C3_EN, LOW);  delay(120);       // assert reset
    digitalWrite(PIN_C3_EN, HIGH); delay(200);       // ROM samples GPIO9
    digitalWrite(PIN_C3_BOOT, HIGH);                 // strap has latched
    c3LastRxMs = 0;
  }
  else if (!strcmp(arg, "hold") || !strcmp(arg, "off")) {
    digitalWrite(PIN_C3_EN, LOW);
    mshBoot("off");
    logLine("C3 held in reset - `ct62 on` (or `release`) to run it again");
  }
  else if (!strcmp(arg, "release") || !strcmp(arg, "on")) {
    digitalWrite(PIN_C3_BOOT, HIGH);                 // normal boot strap
    digitalWrite(PIN_C3_EN, HIGH);                   // out of reset -> boots now
    c3HeldHintShown = false;
    logLine("C3 released - running its current boot partition");
  }
  // ---- the CT62 app launcher / selector (src/rocketview/ct62-launcher) -----
  else if (!strcmp(arg, "menu")) {
    c3GotLine = false;
    c3Send("menu");
    if (c3WaitLine(600)) LOGF("C3< %s", c3LastLine);
    logLine("pick with `ct62 mode meshtastic` or `ct62 mode rocketview`");
  }
  else if (!strncmp(arg, "mode", 4)) {
    const char *m = arg + 4;
    while (*m == ' ') m++;
    if (!*m) { logLine("usage: ct62 mode meshtastic|rocketview|launcher"); return; }
    char b[48];
    snprintf(b, sizeof(b), "boot %s", m);          // the launcher strips 'boot '

    // Release the C3 first (it is held in reset until `ct62 on`), then give it
    // time to boot its launcher before the line goes out.  Without the release
    // the C3 never hears `boot ...`; without the delay the line arrives before
    // its app-link UART is up.  If it is already running this is just the plain
    // link send (a running rocketview answers `boot launcher` itself).
    if (gpio_get_level((gpio_num_t)PIN_C3_EN) == 0) {
      digitalWrite(PIN_C3_BOOT, HIGH);             // normal boot strap
      digitalWrite(PIN_C3_EN, HIGH);               // out of reset -> boots now
      c3HeldHintShown = false;
      logLine("C3 released - waiting for its launcher to come up ...");
      delay(800);                                  // ROM -> bootloader -> launcher
    }

    c3GotLine = false;
    c3Send(b);
    if (c3WaitLine(1000)) LOGF("C3< %s", c3LastLine);
    else                  logLine("C3: no answer yet (still booting?)");
    if (!strncmp(m, "mesh", 4)) {
      mshBoot("mesh");
      logLine("note: a STOCK meshtastic cannot hand back - see the launcher readme");
    } else if (!strncmp(m, "rock", 4)) {
      mshBoot("off");
    }
  }
  // ---- reach the launcher when MESHTASTIC is running ----------------------
  // Meshtastic does not answer on the app link, so the request has to go over
  // the two straps the S3 owns.  Reset with BOOT HIGH first - GPIO9 low at
  // reset selects the ROM downloader instead of the app - and only then assert
  // it.  An image built with src/rocketview/meshtastic/MavCydLauncher.h sees
  // that hold in setup() and sets the boot partition back to factory; a stock
  // image simply ignores it.
  else if (!strcmp(arg, "launcher")) {
    mshBoot("launcher");
    logLine("C3 -> launcher request (reset, then hold BOOT low ~3.5 s)");
    digitalWrite(PIN_C3_BOOT, HIGH);
    digitalWrite(PIN_C3_EN, LOW);   delay(120);
    digitalWrite(PIN_C3_EN, HIGH);  delay(80);   // ROM has sampled GPIO9 = HIGH
    digitalWrite(PIN_C3_BOOT, LOW);              // now assert it for the app
    delay(3500);
    digitalWrite(PIN_C3_BOOT, HIGH);
    c3LastRxMs = 0;
    logLine("C3 BOOT released - a patched Meshtastic will have handed back");
  }
  // ---- `mesh`: throw the C3 straight into Meshtastic, the correct way -------
  // Meshtastic can ONLY be started by the launcher (it is the only firmware that
  // answers `boot <slot>`), and a reset just boots whatever otadata points at -
  // so a blind `boot meshtastic` only works if the launcher happens to be up.
  // This walks the C3 to the launcher first, then tells THAT to boot ota_0:
  //     release EN if held  ->  `boot launcher` (a no-op inside the launcher, a
  //     hand-back from rocketview)  ->  wait for [SELECT APP] (`ct62:menu`)
  //     ->  `boot meshtastic`  ->  the C3 reboots into Meshtastic.
  else if (!strcmp(arg, "mesh")) {
    mshBoot("launcher");                              // walking the C3 to [SELECT APP]
    // Pre-flight: report the pack so a weak or already-sagging supply is visible
    // BEFORE we hand the radio its turn.  This is the level the guard holds to.
    float vb0 = 0;
    if (battVolts(vb0)) LOGF("mesh: battery %.2f V before release", vb0);
    else                logLine("mesh: battery voltage N/A (no INA219, ADC low)");

    if (gpio_get_level((gpio_num_t)PIN_C3_EN) == 0) {   // release it if held
      digitalWrite(PIN_C3_BOOT, HIGH);                  // normal boot strap
      digitalWrite(PIN_C3_EN, HIGH);                    // out of reset -> boots now
      c3HeldHintShown = false;
      logLine("mesh: C3 released - letting it boot ...");
      delay(900);                                       // ROM -> bootloader -> app
    }

    bool launcherUp = false;
    for (int i = 0; i < 3 && !launcherUp; i++) {
      c3GotLine = false;
      c3Send("boot launcher");      // no-op in the launcher; hands rocketview back
      launcherUp = c3WaitFor("ct62:menu", 1600);
    }
    if (!launcherUp) {
      logLine("mesh: no launcher on the link - the C3 is not answering.");
      logLine("      (a STOCK Meshtastic cannot hand back, so if it is already");
      logLine("       running Meshtastic this is expected - check `ct62 mon on`.)");
      return;
    }

    logLine("mesh: launcher is up - booting Meshtastic (ota_0) ...");
    mshBoot("mesh");
    c3GotLine = false;
    c3Send("boot meshtastic");
    if (c3WaitFor("meshtastic", 2500)) LOGF("mesh: C3< %s", c3LastLine);
    else logLine("mesh: no hand-off reply - see `ct62 status` / the C3's DEBUG1 console");

    // Meshtastic is now rebooting with the SX1262 coming up.  Watch the pack and
    // pull the C3 back into reset if the rail is collapsing under the radio's
    // load - that brownout is what otherwise stalls this board for minutes.
    logLine("mesh: watching the rail while the radio comes up ...");
    bool  tripped = false;
    float vmin    = meshRailGuard(tripped);
    if (tripped)
      LOGF("mesh: RAIL COLLAPSE (Vb min %.2f V) - C3 held in reset to protect the board", vmin);
    else if (vmin > 0)
      LOGF("mesh: rail held through the radio bring-up (Vb min %.2f V)", vmin);
    else
      logLine("mesh: no battery reading - could not judge the rail");
    if (!tripped) {
      logLine("mesh: the C3 is booting Meshtastic - give BLE ~10 s to appear.");
      // It is up: read the config + node DB once so the CYD's Meshtastic tab is
      // populated without anyone typing `ct62 proto`.
      mshBoot("link");
      logLine("mesh: reading config + node DB for the Meshtastic tab ...");
      c3Proto(5000, false);
    } else {
      mshBoot("fail");
    }
    // The boot sequence is over, so stop mirroring here - otherwise the CYD's
    // console pane just sits there filling up with the 2 s power-status line.
    c3Mon = false; cydMon = false;
    logLine("mesh: mirroring off - the CYD is showing the node list now");
  }
  else logLine("usage: ct62 status|ping [n]|id|nodedb|proto [listen] [secs]|raw <t>|mon <on|off>|"
               "on|off|reset|boot|hold|release|menu|mode <slot>|mesh|launcher");
}

// ==========================================================================
// debug console
// --------------------------------------------------------------------------
// Reached from three places: the J1 USB port, the DEBUG2 UART header, and
// whatever the CYD sends.  The verb is separated by the first ':' or ' ', so
// "pwr off", "pwr:off" and the CYD's "led1:on" all parse identically.
// Type 'help' for the list.
// ==========================================================================
static uint32_t lastLinkRxMs = 0;              // last byte heard from the CYD
// ---------------- why did we start? ------------------------------------------
// A board that "boots and then stops" is usually RESETTING, not hanging, and the
// reason separates a power fault from a code fault - which is the difference
// between checking the battery and rewriting code.  BROWNOUT here means the
// supply sagged: the biggest load step this board can make is the DCIR probe
// switching the whole +5V rail (see DCIR_AT_BOOT_MS), so that is the first
// suspect, followed by a weak cell or too little charge current to hold the rail
// while the CYD and the rest of 5VOUT1 are drawing.
static const char *resetReasonStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "power-on / reset button";
    case ESP_RST_EXT:       return "external pin";
    case ESP_RST_SW:        return "software (esp_restart)";
    case ESP_RST_PANIC:     return "PANIC - a crash, see the backtrace";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "task watchdog";
    case ESP_RST_WDT:       return "other watchdog";
    case ESP_RST_DEEPSLEEP: return "woke from deep sleep";
    case ESP_RST_BROWNOUT:  return "BROWNOUT - the supply sagged, it is NOT the code";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "unknown";
  }
}

// --------------------------------------------------------------------------
// Crash reporting to the CYD
// --------------------------------------------------------------------------
// A panic takes this chip down before it can say anything, but the RESET REASON
// survives it - so the NEXT boot tells the CYD what happened and it pops up in
// the HUD alert banner (see "alert:" in src/input_link.h):
//     -> alert:<sev>,<text>
// The full exception dump (core / EXCCAUSE / register file / backtrace) still
// goes to THIS console (USB + DEBUG2); the CYD gets the short summary only.
// The counter lives in RTC_NOINIT, so it survives a software reset but not a
// power cycle: "x3" therefore means three crashes in a row with nobody having
// power-cycled the board - a boot loop, not a one-off.
#define CRASH_MAGIC 0x4D435941u                 // 'AYCM'
RTC_NOINIT_ATTR static uint32_t crashMagic;
RTC_NOINIT_ATTR static uint32_t crashCount;

// --- the panic's own words -------------------------------------------------
// A crashed chip cannot transmit, so the only way the CYD can show the REAL
// exception is to record it and forward it on the NEXT boot.  The panic handler
// prints "Guru Meditation Error: ..." through esp_rom_printf, so a SECOND ROM
// console channel tees that text into a ring in RTC_NOINIT memory:
//     Guru Meditation Error: Core 0 panic'ed (Unhandled debug exception)
//     Debug exception reason: Stack canary watchpoint triggered (IDLE0)
// The tee restarts the write pointer when it sees "Gu", so what survives is the
// START of the banner - the part that names the core and the exception.
#define CRASHLOG_LEN   320
#define CRASHLOG_MAGIC 0x48435241u              // 'ARCH'
RTC_NOINIT_ATTR static char     crashLog[CRASHLOG_LEN];
RTC_NOINIT_ATTR static uint32_t crashLogPos;
RTC_NOINIT_ATTR static uint32_t crashLogMagic;
// Armed only AFTER reportLastCrash() has read (and cleared) the ring, so this
// boot's own console chatter cannot overwrite the panic text we came to read.
static bool crashLogArmed = false;

static void IRAM_ATTR crashLogPutc(char c) {
  // This runs INSIDE the panic handler: IRAM-safe, no locks, no flash.
  if (!crashLogArmed) return;
  static uint8_t m = 0;
  if (c == 'G')                m = 1;
  else if (m == 1 && c == 'u') { m = 2; crashLogPos = 0; }   // start of the banner
  else                         m = 0;
  if (crashLogPos < CRASHLOG_LEN - 1) {
    crashLog[crashLogPos++] = c;
    crashLog[crashLogPos]   = 0;
  }
}

// the CYD's banner text is capped at 50 chars, so keep every alert short
static void cydAlert(const char *txt, unsigned sev) {
  char b[80];
  snprintf(b, sizeof(b), "alert:%u,%s", sev, txt);
  sendLine(b);
}

static void reportLastCrash() {
  const esp_reset_reason_t rr = esp_reset_reason();
  const bool crashed = (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT ||
                        rr == ESP_RST_WDT   || rr == ESP_RST_BROWNOUT);

  // First crash = x1.  RTC_NOINIT is garbage after a power cycle, so a crash
  // that follows one still has to report 1 (not 0) - only a crash that follows a
  // crash can count up.
  if (crashed) crashCount = (crashMagic == CRASH_MAGIC) ? crashCount + 1 : 1;
  else         crashCount = 0;
  crashMagic = CRASH_MAGIC;
  if (!crashed) {                                // tidy boot: drop any stale log
    crashLog[0] = 0; crashLogPos = 0;
    crashLogMagic = CRASHLOG_MAGIC; crashLogArmed = true;
    return;
  }

  const char *word = (rr == ESP_RST_PANIC)    ? "PANIC"    :
                     (rr == ESP_RST_INT_WDT)  ? "INT_WDT"  :
                     (rr == ESP_RST_TASK_WDT) ? "TASK_WDT" :
                     (rr == ESP_RST_WDT)      ? "WDT"      :
                     (rr == ESP_RST_BROWNOUT) ? "BROWNOUT" : "CRASH";

  // pull the core and the exception out of the banner the tee captured
  char core[6] = "?";
  char why[52] = "";
  if (crashLogMagic == CRASHLOG_MAGIC && crashLog[0]) {
    const char *p = strstr(crashLog, "Core");
    if (p) {
      p += 4;
      while (*p == ' ') p++;
      if (*p >= '0' && *p <= '9') { core[0] = *p; core[1] = 0; }
    }
    p = strstr(crashLog, "reason: ");
    if (p) {
      p += 8;
      int n = 0;
      while (*p && *p != '\r' && *p != '\n' && n < (int)sizeof(why) - 1) why[n++] = *p++;
      while (n > 0 && why[n - 1] == ' ') n--;
      why[n] = 0;
    }
  }

  LOGF("!! IO board %s, core %s, crash x%u", word, core, (unsigned)crashCount);
  if (why[0]) LOGF("!!    %s", why);
  LOGF("!!    (the register dump + backtrace is above on this console)");

  // The CYD's banner shows up to three lines, newest FIRST - so send the least
  // important one first and let the headline land on top.
  char l[56];
  snprintf(l, sizeof(l), "reset x%u - see its console", (unsigned)crashCount);
  cydAlert(l, 2);
  cydAlert(why[0] ? why : "no exception text captured", 2);
  snprintf(l, sizeof(l), "IO board %s, core %s", word, core);
  cydAlert(l, 2);                                // 2 = CRITICAL -> red, 12 s

  // hand the ring over to this run
  crashLog[0] = 0; crashLogPos = 0;
  crashLogMagic = CRASHLOG_MAGIC; crashLogArmed = true;
}

// ---------------- power: clock + radios (see the note near the top) ----------
static void setCpuMhz(uint32_t mhz) {
  if (!mhz) return;                              // 0 = leave it alone
  const uint32_t was = getCpuFrequencyMhz();
  if (!setCpuFrequencyMhz(mhz)) {
    LOGF("cpu: %lu MHz refused by the core (still %lu MHz)",
         (unsigned long)mhz, (unsigned long)getCpuFrequencyMhz());
  } else {
    LOGF("cpu: %lu -> %lu MHz", (unsigned long)was, (unsigned long)getCpuFrequencyMhz());
  }
}

// Neither radio is used by this firmware.  This proves that and cleans up after
// anything that might have started BT behind our back.
static void radiosOff() {
#if SOC_BT_SUPPORTED
  if (btStarted()) { btStop(); logLine("BT: was RUNNING - stopped"); }
  else             logLine("BT: not running (nothing here starts it)");
#else
  logLine("BT: not supported on this SoC");
#endif
  logLine("WiFi: never initialised (no WiFi.begin anywhere) - radio idle, PHY not up");
}

static void cmdCpu(const char *arg) {
  if (*arg) {
    const int m = atoi(arg);
    if (m < 10 || m > 240) {
      LOGF("cpu is %lu MHz - usage: cpu 40|80|160|240", (unsigned long)getCpuFrequencyMhz());
      return;
    }
    setCpuMhz((uint32_t)m);
  } else {
    LOGF("CPU: %lu MHz", (unsigned long)getCpuFrequencyMhz());
  }
}
static void cmdRadio() {
  radiosOff();
  LOGF("CPU: %lu MHz", (unsigned long)getCpuFrequencyMhz());
}

static void cmdHelp() {
  logLine("GCSio " GCSIO_FW_VER " - debug commands (USB / DEBUG2 / link):");
  logLine("  help | ?            this list");
  logLine("  verbose [on|off]    periodic status line (default on)");
  logLine("  status              uptime, heap, rail, charger, battery, CYD");
  logLine("  bat                 battery volts / current / power");
  logLine("  amps                battery current only (mA)");
  logLine("  chg                 charger state + charge-current picture");
  logLine("  pwr [on|off|cycle]  +5V rail (Q5) - no arg reports state");
  logLine("  dcir                battery internal resistance (steps +5V)");
  logLine("  ina                 INA219 raw + decoded registers");
  logLine("  i2c                 scan the I2C bus");
  logLine("  enc                 encoder position + switch states");
  logLine("  encmon              watch the encoder pins for 5 s (hardware vs firmware)");
  logLine("  gps [on|off|raw]    fix state / hand UART2 to the GPS / dump its raw NMEA");
  logLine("  cpu [mhz]           show or set the core clock (40 MHz by default)");
  logLine("  radio               report both radios; stops BT if it is running");
  logLine("  led1|led2 on|off|pulse[:n]");
  logLine("  buzz [ms]           buzzer test (default 150 ms)");
  logLine("  ct62 status         C3 link counters + EN / BOOT state");
  logLine("  ct62 ping [n]       comms test to the C3, prints each round-trip");
  logLine("  ct62 id             ask the C3 to identify itself");
  logLine("  ct62 nodedb         dump the mesh node DB (patched Meshtastic only)");
  logLine("  ct62 proto [sec]    test the Meshtastic PROTO api on the app link");
  logLine("  ct62 proto listen   report proto frames only, no handshake");
  logLine("  alert <text>        fire a test alert pop-up on the CYD");
  logLine("  ct62 raw <text>     send arbitrary text, show the reply");
  logLine("  ct62 mon [on|off]   mirror C3 traffic on this console");
  logLine("  ct62 menu           show the C3 launcher's [SELECT APP] menu");
  logLine("  ct62 mode <slot>    release the C3, then boot meshtastic | rocketview | launcher");
  logLine("  ct62 mesh           boot Meshtastic via the launcher, guarding the rail");
  logLine("  ct62 launcher       back to [SELECT APP] from Meshtastic (via the straps)");
  logLine("  ct62 on|off         start the C3 / hold it back in reset (boot default: off)");
  logLine("  ct62 reset|boot|hold|release    control the C3's EN / BOOT straps");
}

static void cmdVerbose(const char *arg) {
  if (!*arg) verbose = !verbose;
  else       verbose = (!strcmp(arg, "on") || !strcmp(arg, "1"));
  LOGF("verbose logging %s", verbose ? "ON" : "OFF");
}

static void cmdStatus() {
  float v = 0, a = 0;
  bool ok = inaRead(v, a);
  LOGF("uptime %lu s   heap %u B   encoder %ld   SW %s   SW2 %s",
       (unsigned long)(millis() / 1000UL), (unsigned)ESP.getFreeHeap(), (long)linkPos,
       gpio_get_level((gpio_num_t)PIN_ENC_SW) ? "up" : "DOWN",
       gpio_get_level((gpio_num_t)PIN_SW2)    ? "up" : "DOWN");
  LOGF("+5V rail %s   charger %s   INA219 %s",
       gpio_get_level((gpio_num_t)PIN_EN_5V) ? "ON" : "OFF",
       lastCharging ? "CHARGING" : "idle", inaOk ? "ok" : "ABSENT");
  if (ok) LOGF("battery %.3f V   %+.0f mA   %.2f W", v, a * 1000.0f, v * a);
  if (lastLinkRxMs)
    LOGF("CYD: last message %.1f s ago", (millis() - lastLinkRxMs) / 1000.0f);
  else
    logLine("CYD: nothing heard yet");
}

static void cmdBat() {
  float v = 0, a = 0;
  if (inaRead(v, a)) {
    LOGF("battery %.3f V   %+.0f mA   %.2f W    (ADC cross-check %u mV)",
         v, a * 1000.0f, v * a, (unsigned)analogReadMilliVolts(PIN_VBAT_ADC));
  } else {
    float av = 0; battVolts(av);
    LOGF("INA219 absent - ADC only: %.2f V", av);
  }
}

static void cmdAmps() {
  float v = 0, a = 0;
  if (!inaRead(v, a)) { logLine("INA219 absent - no current measurement"); return; }
  LOGF("%+.1f mA   (%.2f W at %.3f V)", a * 1000.0f, v * a, v);
}

// Both the cell and the LTC4054 outputs meet at /BAT+, which is UPSTREAM of the
// 0.1R shunt, so R4 sees the LOAD current and not the charge current.  Charge
// current can therefore only be inferred from the programmed value
// (1000 V / R_PROG) plus the /CHRG state: I_batt ~= I_prog - I_load.
static void cmdChg() {
  const float iProg = 2.0f * (1000.0f / 10000.0f);        // R34/R36 = 10k -> 100 mA
  float v = 0, a = 0;
  bool ok = inaRead(v, a);
  LOGF("charger %s   programmed %.0f mA total (2 x %.0f mA with 10k PROG)",
       lastCharging ? "CHARGING" : "idle", iProg * 1000.0f, iProg * 500.0f);
  if (!ok) { logLine("INA219 absent - cannot infer charge current"); return; }
  LOGF("load %.0f mA  ->  battery charge current ~= %.0f mA (inferred, CC mode)",
       a * 1000.0f, (iProg - a) * 1000.0f);
}
static void cmdPwr(const char *arg) {
  if (!*arg) {
    LOGF("+5V rail (GPIO11 -> Q4 -> Q5) is %s",
         gpio_get_level((gpio_num_t)PIN_EN_5V) ? "ON" : "OFF");
    return;
  }
  if      (!strcmp(arg, "on"))  { digitalWrite(PIN_EN_5V, HIGH); LOGF("+5V rail ON"); }
  else if (!strcmp(arg, "off")) { digitalWrite(PIN_EN_5V, LOW);  LOGF("+5V rail OFF"); }
  else if (!strcmp(arg, "cycle")) {
    digitalWrite(PIN_EN_5V, LOW);
    logLine("+5V rail OFF (1 s)...");
    delay(1000);
    digitalWrite(PIN_EN_5V, HIGH);
    logLine("+5V rail ON");
  } else logLine("usage: pwr [on|off|cycle]");
}

static void cmdIna() {
  if (!inaOk) { logLine("INA219 absent"); return; }
  int16_t cfg = 0, bus = 0, sh = 0;
  if (!inaRd16(0x00, cfg) || !inaRd16(0x02, bus) || !inaRd16(0x01, sh)) {
    logLine("INA219 read failed");
    return;
  }
  float vb = (float)((uint16_t)bus >> 3) * 0.004f;
  float vs = (float)sh * 0.00001f;
  LOGF("addr 0x%02X  cfg 0x%04X  busraw 0x%04X  overflow %d",
       INA_ADDR, (uint16_t)cfg, (uint16_t)bus, (int)((uint16_t)bus & 1));
  LOGF("Vbus %.3f V (at IN-)   Vshunt %+.3f mV   I %+.1f mA   Vbat %.3f V",
       vb, vs * 1000.0f, vs / SHUNT_OHMS * 1000.0f, vb + vs);
}

static void cmdI2c() {
  int n = 0;
  logLine("I2C scan (SDA 8 / SCL 9):");
  for (uint8_t a = 1; a < 0x7F; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { LOGF("  0x%02X", a); n++; }
  }
  if (!n) logLine("  nothing found");
}

// enc               report everything
// enc detent <n>    set transitions-per-click live (no reflash)
static void cmdEnc(const char *arg) {
  if (!strncmp(arg, "detent", 6)) {
    const char *v = arg + 6;
    while (*v == ' ') v++;
    const int n = atoi(v);
    if (n < 1 || n > 16) {
      LOGF("detent is %d - one click = that many valid transitions (1..16)", (int)encDetent);
      return;
    }
    noInterrupts();
    encDetent = (int16_t)n;
    encQuad   = 0;
    interrupts();
    LOGF("ENC_DETENT = %d now  (one click = %d transitions)", n, n);
    return;
  }
  LOGF("pos %ld   A %d B %d   SW %s   SW2 %s   accum %ld   quad %d   trans %lu   detent %d",
       (long)linkPos, gpio_get_level((gpio_num_t)PIN_ENC_A),
       gpio_get_level((gpio_num_t)PIN_ENC_B),
       gpio_get_level((gpio_num_t)PIN_ENC_SW) ? "up" : "DOWN",
       gpio_get_level((gpio_num_t)PIN_SW2)    ? "up" : "DOWN", (long)encAccum,
       (int)encQuad, (unsigned long)encSteps, (int)encDetent);
}

// ---------------------------------------------------------------------------
// encmon - settle "is the encoder even reaching the S3?" in one shot.
// It samples both pins directly, bypassing the ISR entirely, and reports BOTH
// the raw pin activity and the interrupt counter.  Three outcomes, three very
// different problems - run it and turn the knob one detent.
// ---------------------------------------------------------------------------
static void cmdEncMon() {
  logLine("watching the encoder for 5 s - TURN THE KNOB NOW (one detent is enough)");
  const uint8_t idle = (uint8_t)((gpio_get_level((gpio_num_t)PIN_ENC_A) << 1) |
                                  gpio_get_level((gpio_num_t)PIN_ENC_B));
  LOGF("  idle levels: A %d  B %d", (idle >> 1) & 1, idle & 1);

  const uint32_t t0   = millis();
  const uint32_t irq0 = encSteps;
  uint8_t  last = 0xFF;
  uint32_t changes = 0;
  while (millis() - t0 < 5000) {
    const uint8_t cur = (uint8_t)((gpio_get_level((gpio_num_t)PIN_ENC_A) << 1) |
                                   gpio_get_level((gpio_num_t)PIN_ENC_B));
    if (cur != last) {
      LOGF("  %5lu ms   A %d  B %d", (unsigned long)(millis() - t0), (cur >> 1) & 1, cur & 1);
      last = cur;
      changes++;
    }
    delayMicroseconds(100);            // fast enough to catch every edge
  }

  const uint32_t irq = encSteps - irq0;
  LOGF("pin changes seen: %lu    ISR transitions: %lu",
       (unsigned long)changes, (unsigned long)irq);
  if (!changes) {
    logLine("VERDICT: GPIO21/GPIO1 never moved - the S3 sees NO signal at all.");
    logLine("  That is hardware: an open joint on /CLK or /DT, a dead encoder, or the");
    logLine("  module not seated.  Meter those two nets to their encoder pins.");
  } else if (!irq) {
    logLine("VERDICT: the pins DO move but no interrupt fired - attachInterrupt problem.");
  } else {
    logLine("VERDICT: pins move and interrupts fire, so it is the accumulator - tell me");
    logLine("  the two numbers above and the idle levels.");
  }
}

// gps            report the state of things
// gps on         hand UART2 to the GPS   (9600, RX 40 / TX 39)
// gps off        hand UART2 back to the CT62 (115200, RX 16 / TX 15)
// gps raw        dump whatever the GPS UART is producing, for 5 s
static void cmdGpsRaw() {
  if (!gpsStream) { logLine("the GPS does not own UART2 - run `gps on` first"); return; }
  logLine("dumping the GPS UART raw for 5 s - you want $..GGA / $..RMC lines");
  uint32_t bytes = 0, lines = 0, dollars = 0, printed = 0;
  char line[128]; size_t n = 0;
  const uint32_t t0 = millis();
  while (millis() - t0 < 5000) {
    while (gpsStream->available() > 0) {
      const char c = (char)gpsStream->read();
      bytes++;
      if (c == '$') dollars++;
      if (c == '\n' || c == '\r') {
        if (n) { line[n] = 0; if (printed < 12) { LOGF("  |%s", line); printed++; } n = 0; lines++; }
      } else if (n < sizeof(line) - 1) {
        line[n++] = c;
      } else {
        n = 0;
      }
    }
    delay(1);
  }
  LOGF("%lu bytes / %lu lines / %lu '$' in 5 s at %d baud",
       (unsigned long)bytes, (unsigned long)lines, (unsigned long)dollars, GPS_BAUD);
  if (!bytes) {
    logLine("VERDICT: nothing at all on GPIO40. The module is not on this header, or the 5V");
    logLine("  rail is off / just power-cycled it (DCIR toggles that rail - see the note at");
    logLine("  the top), or it is wired the other way round. Meter GPIO40: it should idle");
    logLine("  near 3.3V and twitch as NMEA arrives.");
  } else if (!dollars) {
    logLine("VERDICT: bytes arriving but no '$' - almost certainly the wrong BAUD.");
    logLine("  Try 38400 or 115200 by editing GPS_BAUD.");
  } else {
    logLine("VERDICT: real NMEA is arriving. If `gps` still says no fix, the module simply");
    logLine("  has no lock yet - that needs sky and 30 s+ after a cold start.");
  }
}
static void cmdGps(const char *arg) {
  if      (!strcmp(arg, "on"))  { gpsOn(); }
  else if (!strcmp(arg, "off")) { gpsOff(); }
  else if (!strcmp(arg, "raw")) { cmdGpsRaw(); return; }

  if (gpsStream) {
    if (fixSent) LOGF("GPS %s   (updated %.1f s ago)", lastGps, (millis() - lastFixMs) / 1000.0f);
    else LOGF("GPS: no fix yet - software uart on GPIO%d at %d baud (try `gps raw`)",
              GPS_RX, GPS_BAUD);
  } else {
    logLine("GPS: receiver off - `gps on` starts the software uart (takes no UART)");
  }
}

static void cmdLed(int idx, const char *arg) {
  char act[16];
  const char *c = strchr(arg, ':');
  size_t n = c ? (size_t)(c - arg) : strlen(arg);
  if (n >= sizeof(act)) n = sizeof(act) - 1;
  memcpy(act, arg, n); act[n] = 0;
  if      (!strcmp(act, "on"))    { leds[idx].toggles = 0; ledWrite(idx, true); }
  else if (!strcmp(act, "off"))   { leds[idx].toggles = 0; ledWrite(idx, false); }
  else if (!strcmp(act, "pulse")) {
    int times = c ? atoi(c + 1) : 3;
    if (times < 1)  times = 1;
    if (times > 20) times = 20;
    startPulse(idx, times);
  } else logLine("usage: led1|led2 on|off|pulse[:n]");
}

static void cmdBuzz(const char *arg) {
  int ms = (arg && *arg) ? atoi(arg) : 150;
  if (ms < 10)   ms = 10;
  if (ms > 2000) ms = 2000;
  LOGF("buzzer %d ms", ms);
  digitalWrite(PIN_BUZZ, HIGH); delay(ms); digitalWrite(PIN_BUZZ, LOW);
}
static void runCmd(char *line, bool quiet) {
  char *sep = strpbrk(line, ": ");
  const char *arg = "";
  if (sep) { *sep = 0; arg = sep + 1; }
  if (!*line) return;
  if      (!strcmp(line, "help") || !strcmp(line, "?")) cmdHelp();
  else if (!strcmp(line, "verbose")) cmdVerbose(arg);
  else if (!strcmp(line, "status"))  cmdStatus();
  else if (!strcmp(line, "bat"))     cmdBat();
  else if (!strcmp(line, "amps"))    cmdAmps();
  else if (!strcmp(line, "chg"))     cmdChg();
  else if (!strcmp(line, "pwr"))     cmdPwr(arg);
  else if (!strcmp(line, "dcir"))    measureDcir();
  else if (!strcmp(line, "ina"))     cmdIna();
  else if (!strcmp(line, "i2c"))     cmdI2c();
  else if (!strcmp(line, "enc"))     cmdEnc(arg);
  else if (!strcmp(line, "encmon"))  cmdEncMon();
  else if (!strcmp(line, "gps"))     cmdGps(arg);
  else if (!strcmp(line, "cpu"))     cmdCpu(arg);
  else if (!strcmp(line, "radio"))   cmdRadio();
  else if (!strcmp(line, "led1"))    cmdLed(0, arg);
  else if (!strcmp(line, "led2"))    cmdLed(1, arg);
  else if (!strcmp(line, "buzz"))    cmdBuzz(arg);
  else if (!strcmp(line, "ct62"))    cmdC3(arg);
  else if (!strcmp(line, "msh"))     c3MeshRequest();   // CYD: start/refresh the Mesh tab
  else if (!strcmp(line, "alert"))   cydAlert(arg[0] ? arg : "TEST alert - IO board", 2);
  else if (!strcmp(line, "CYD") || !strcmp(line, "hb")) { /* link chatter */ }
  else if (!quiet) LOGF("?  unknown '%s' - try 'help'", line);
}

static void pumpOne(Stream &s, char *buf, size_t &len, bool viaLink) {
  while (s.available() > 0) {
    char c = (char)s.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; runCmd(buf, viaLink); len = 0; }
    } else if (len < 127) buf[len++] = c;
    else len = 0;                              // over-long: drop it
  }
}
static void pollConsole() {
  static char   usb[128], dbg[128], lnk[128];
  static size_t usbLen = 0, dbgLen = 0, lnkLen = 0;
  pumpOne(Serial,  usb, usbLen, false);        // J1 USB
  pumpOne(Serial0, dbg, dbgLen, false);        // DEBUG2 header
  if (Serial1.available()) lastLinkRxMs = millis();
  pumpOne(Serial1, lnk, lnkLen, true);         // CYD (quiet about unknowns)
}

// ---------------- verbose periodic status -----------------------------------
static void pollVerbose() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (!verbose || (now - lastMs) < VERBOSE_MS) return;
  lastMs = now;
  const char *rail = gpio_get_level((gpio_num_t)PIN_EN_5V) ? "ON" : "OFF";
  const char *chg  = lastCharging ? "chg" : "---";
  char c3[12];
  if (c3LastRxMs) snprintf(c3, sizeof(c3), "C3:%lus", (unsigned long)((now - c3LastRxMs) / 1000UL));
  else            snprintf(c3, sizeof(c3), "C3:--");
  float v = 0, a = 0;
  if (inaRead(v, a))
    LOGF("[%6lus] +5V %-3s %s %-7s batt %5.2f V %+6.0f mA %6.2f W  enc %-4ld heap %u",
         (unsigned long)(now / 1000UL), rail, chg, c3, v, a * 1000.0f, v * a,
         (long)linkPos, (unsigned)ESP.getFreeHeap());
  else
    LOGF("[%6lus] +5V %-3s %s %-7s batt n/a (no INA219)  enc %-4ld heap %u",
         (unsigned long)(now / 1000UL), rail, chg, c3, (long)linkPos,
         (unsigned)ESP.getFreeHeap());
}

// ---------------- heartbeat -------------------------------------------------
static void pollHeartbeat() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (now - lastMs >= HEARTBEAT_MS) { lastMs = now; sendLine("hb"); }
}

// ==========================================================================
// Arduino entry points
// ==========================================================================
void setup() {
  // ---- C3 (HT-CT62) strap FIRST: hold it in RESET until a command starts it.
  // The C3 runs Meshtastic/radio firmware; its LoRa + WiFi + BLE bring-up pulls
  // a large, spiky current from the shared rail.  Doing that in the middle of
  // THIS board's boot browns out the supply and the GCS firmware resets just
  // after setup() - the "boots, prints the last line, then sits dead until the
  // C3 finishes booting" symptom.  So the C3 is clamped in reset at the earliest
  // instant we get control and only run on demand:
  //     ct62 on      start it (its current boot partition)
  //     ct62 off     hold it in reset again
  // BOOT is kept HIGH so a release is always a NORMAL app boot, never the ROM
  // downloader (GPIO9 LOW would select that).
  pinMode(PIN_C3_EN,   OUTPUT); digitalWrite(PIN_C3_EN, LOW);    // held in reset
  pinMode(PIN_C3_BOOT, OUTPUT); digitalWrite(PIN_C3_BOOT, HIGH); // normal boot

  Serial0.begin(115200);                        // DEBUG2 header (UART0)
  Serial.begin(115200);                         // J1 USB verbose console
  // CRITICAL on an S3 with a USB console.  HWCDC::write() waits inside
  // xRingbufferSend() for tx_timeout_ms - 100 ms BY DEFAULT - for EVERY byte,
  // whenever the host is not draining the ring buffer.  A 40-character log line
  // can therefore block for seconds, and with nothing reading that port (monitor
  // closed, host stalled, or the port held by another process) the firmware looks
  // stone dead while interrupts - and the brownout ISR - keep working.  That is
  // the "the S3 is alive but it is not running code" symptom exactly.
  // 0 = never wait: drop the byte instead of freezing the firmware.
  Serial.setTxTimeoutMs(0);
  delay(150);

  // Tee the ROM console into RTC memory, so a panic's own words ("Guru
  // Meditation Error: Core 0 panic'ed ... Stack canary ...") survive the reset
  // for the NEXT boot to forward to the CYD.  Channel 1 - the real console - is
  // deliberately left alone, so the dump still reads normally here.
  esp_rom_install_channel_putc(2, crashLogPutc);
  logLine("");
  LOGF("=== GCSio I/O controller %s ===", GCSIO_FW_VER);
  logLine("debug console ready - type 'help'");
  LOGF("last reset: %s", resetReasonStr(esp_reset_reason()));

  // As early as we sensibly can: drop the core clock and confirm neither radio
  // is up.  See the power note near the top for why this is safe on this board.
  setCpuMhz(GCSIO_CPU_MHZ);
  radiosOff();

  // +5V rail: HIGH = ON (Q4 pulls Q5's gate down).  R16 is an UNFITTED bypass
  // jumper, so this pin is what actually brings the rail up - and dcirMeasure()
  // toggles it as the DCIR stimulus, so it must be left HIGH afterwards.
  pinMode(PIN_EN_5V, OUTPUT);
  digitalWrite(PIN_EN_5V, HIGH);

  pinMode(PIN_ENC_A,    INPUT_PULLUP);
  pinMode(PIN_ENC_B,    INPUT_PULLUP);
  pinMode(PIN_ENC_SW,   INPUT_PULLUP);
  pinMode(PIN_SW2,      INPUT_PULLUP);
  pinMode(PIN_CHRG,     INPUT);                              // pulled up on board
  pinMode(PIN_USB_IN,   INPUT);
  pinMode(PIN_LED1,     OUTPUT); digitalWrite(PIN_LED1, LOW);
  pinMode(PIN_LED2,     OUTPUT); digitalWrite(PIN_LED2, LOW);
  pinMode(PIN_LED_STAT, OUTPUT); digitalWrite(PIN_LED_STAT, LOW);
  pinMode(PIN_BUZZ,     OUTPUT); digitalWrite(PIN_BUZZ, LOW);

  // the CYD link and the CT62 app link are both hardware UARTs and always up.
  // The GPS is a bit-banged receiver on GPS_RX and takes no UART at all, so it
  // can never conflict with the CT62.
  Serial1.begin(INPUT_LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
  Serial2.begin(C3_BAUD, SERIAL_8N1, C3_RX, C3_TX);   // -> U1 HT-CT62

  // The CYD link is up now, so tell it if the LAST boot ended in a crash.
  reportLastCrash();
#if GCSIO_GPS
  gpsOn();
#endif
  // (C3 EN/BOOT were configured at the very top of setup() and the C3 is HELD
  // in reset on boot - see the comment there.  Serial2 stays up regardless so the
  // link is ready the moment the operator runs `ct62 on`.)
  logLine("C3 held in reset - `ct62 on` to start it");

  Wire.begin(8 /*SDA*/, 9 /*SCL*/, 400000);                  // INA219 + EEPROM
  inaOk = inaInit();
  analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);

  encPrev = (uint8_t)((gpio_get_level((gpio_num_t)PIN_ENC_A) << 1) |
                       gpio_get_level((gpio_num_t)PIN_ENC_B));
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderISR, CHANGE);

  btnRawPrev = btnStable = (gpio_get_level((gpio_num_t)PIN_ENC_SW) != 0);
  sw2RawPrev = sw2Stable = (gpio_get_level((gpio_num_t)PIN_SW2) != 0);
  lastCharging = (gpio_get_level((gpio_num_t)PIN_CHRG) == 0);

  ledSelfTest();                                             // -> "led_test_ok"
  sendLine("rp_ok");
  sendLine(lastCharging ? "bat:charging_started" : "bat:charge_stopped");
#if !GCSIO_GPS
  sendLine("gps:nofix");            // no GPS: say so once, don't leave it stale
#endif
  LOGF("INA219 %s   charger %s   +5V rail %s",
       inaOk ? "ok" : "ABSENT", lastCharging ? "CHARGING" : "idle",
       gpio_get_level((gpio_num_t)PIN_EN_5V) ? "ON" : "OFF");
}

void loop() {
  // FIRST, and deliberately before anything that prints: if a console write ever
  // blocks, the D4 heartbeat must still be running, so "is the firmware alive?"
  // stays answerable even when the console is the thing that is stuck.
  pollAliveLed();
  flushEncoder();
  pollEncoderButton();
  pollSw2();
  pollCharger();
  pollBattery();
  pollGps();
  c3Pump();
  pollConsole();
  pollDcir();
  pollVerbose();
  updatePulses();
  pollHeartbeat();
}



