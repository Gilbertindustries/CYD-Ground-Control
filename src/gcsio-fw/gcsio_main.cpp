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
//   GPIO14 buzzer (R28 100R) - a PASSIVE transducer: it needs a square wave, not
//          a static level (see buzzTone()).  Fitted but not part of the CYD
//          protocol.
//   GPIO19/20 -> J1 USB header = Serial  (the verbose debug console)
//   GPIO43/44 UART0 -> was the "DEBUG2" header.  UART0 now drives the GPS on
//          GPIO39/40 through the GPIO matrix, so that header is SILENT and the
//          console is the J1 USB port only (the S3 has three UARTs and this board
//          wants four ports - the human-paced console is the best one to lose).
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
#define PIN_BUZZ       14      // passive transducer -> LEDC square wave, not DC
#define BUZZ_FREQ    2731      // resonance of the usual 12 mm transducers
// Button-click tick: exactly a fifth above BUZZ_FREQ, so it reads as "a bit
// higher" but stays close enough to resonance to remain reasonably loud (a
// passive part is quieter the further you drive it from its resonance).
#define BUZZ_CLICK_FREQ 4096
#define BUZZ_CLICK_MS     28   // ~30 ms: a tick, not a beep
#define PIN_VBAT_ADC    4
#define PIN_CHRG        6      // LTC4054 /CHRG - active LOW
#define PIN_USB_IN     10
#define PIN_EN_5V      11

#define LINK_TX        17      // -> CYD RX   (header UART3)
#define LINK_RX        18      // <- CYD TX   (header UART3)
#define GPS_TX         39      // -> GPS RX   (header "UART2" 5V)
#define GPS_RX         40      // <- GPS TX   (header "UART2" 5V)
// Baud.  This is a RUNTIME value, not a compile-time constant: a module whose
// port has been reconfigured (or that simply is not a 9600 part) was otherwise a
// rebuild-to-test exercise.  `gps baud <rate>` changes it, and the software
// sampler reads it live - no rebuild, not even a `gps off`/`on`.
#define GPS_BAUD_DEF 9600
static uint32_t gpsBaud = GPS_BAUD_DEF;
// u-blox M6 Neo power saving.  The GPS is a receive-only SOFTWARE uart for NMEA,
// but we still own its RX line - so at `gps on` we bit-bang three UBX-CFG frames
// out to tell the module to be cheap: 1 Hz nav rate, Power Save Mode (cyclic),
// then save the config so it survives a power cycle.  Everything else (a module
// that is not u-blox) simply ignores the frames, so this is safe to leave on.
#define GPS_UBX_PSM     1      // 0 = never send UBX config to the module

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
//   UART0 / Serial0 -> the GPS  (GPIO39 RX / GPIO40 TX, via the GPIO matrix)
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
#define GCSIO_GPS       1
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
#define INA_CFG_FAST     0x399F   // 32V, +/-320mV, 12-bit, continuous
#define INA_CFG_AVG      0x399F   // same: dcirMeasure() already averages DCIR_SAMPLES in software
// NOTE the gain field is bits 12-11 of the config register: "11" = +/-320mV,
// "00" = +/-40mV.  The previous values (0x279F / 0x2B57) encoded +/-40mV and
// +/-80mV, so the shunt channel SATURATED at +40mV = +400mA at 0.1R - which is
// exactly the "locked at 400 mA" figure, with every lighter/brighter load hidden
// behind the clamp.  0x399F = 32V | gain 11 | BADC 12-bit | SADC 12-bit | continuous
// (the canonical Adafruit/INA219 default, so it is known to read back cleanly).

// ---------------- logging ---------------------------------------------------
// ONE console: the J1 USB port (Serial = USB-Serial-JTAG on GPIO19/20).  There is
// no UART0 mirror any more - UART0 drives the GPS (see gpsOn()), which leaves the
// DEBUG2 header (GPIO43/44) silent.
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

static SemaphoreHandle_t linkMux = nullptr;    // Serial1 goes out from two cores

// ONE atomic line to the CYD.  Serial1 is written from two cores (the loop and
// the Meshtastic task) and from two places on each (sendLine for real traffic,
// logLine for the mirrored console).  Every write MUST come through here or the
// CYD sees lines interleaved mid-way - and its reader drops a whole line when
// that happens, which is how `msh:boot,ready` could vanish and leave the tab
// stuck on the boot console with the log still scrolling.
static void linkWrite(const char *s) {
  if (!linkMux) { Serial1.println(s); return; }
  if (xSemaphoreTake(linkMux, portMAX_DELAY) == pdTRUE) {
    Serial1.println(s);
    xSemaphoreGive(linkMux);
  }
}

static void logLine(const char *s) {
  // Belt and braces.  Serial (HWCDC) is already set to a 0 ms TX timeout, but a
  // full USB ring buffer, or a host that opened the port and stopped draining
  // it, must never be able to wedge the firmware - so skip the USB copy when it
  // will not fit.  A dropped log line is always better than a frozen board.
  if (Serial) {
    const int need = (int)strlen(s) + 2;
    if (Serial.availableForWrite() >= need) Serial.println(s);
  }
  // No UART0 mirror any more: UART0 belongs to the GPS now (see gpsOn()), so the
  // DEBUG2 header (GPIO43/44) is silent and the console is the J1 USB port alone.
  if (cydMon && strncmp(s, "TX  ", 4) != 0) {  // -> the CYD's Meshtastic log screen
    char lb[208];
    snprintf(lb, sizeof(lb), "log:%.200s", s);  // ONE atomic write
    linkWrite(lb);
  }
}
#define LOGF(...) do { char _lb[192]; snprintf(_lb, sizeof(_lb), __VA_ARGS__); logLine(_lb); } while (0)

// ---------------- link ------------------------------------------------------
static void sendLine(const char *s) {
  linkWrite(s);                                // atomic - see linkWrite above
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

// `inasweep` - min/max of the shunt current over 3 s.  Sweep the CYD's brightness
// (or unplug it) while this runs: the span IS that load's contribution, and at
// 0.1 mA resolution even a few mA shows.  This is the tool for "the meter does
// not move" - a clamped/saturated channel shows a span of ~0.
static void cmdInaSweep() {
  logLine("inasweep: 3 s of shunt current - change the load (CYD brightness) NOW");
  int16_t mn = 32767, mx = -32768;
  uint32_t t0 = millis();
  while ((uint32_t)(millis() - t0) < 3000) {
    int16_t sh = 0;
    if (inaRd16(0x01, sh)) { if (sh < mn) mn = sh; if (sh > mx) mx = sh; }
    delay(5);
  }
  if (mx < mn) { logLine("inasweep: no readings"); return; }
  float imin = (mn * 0.00001f) / SHUNT_OHMS * 1000.0f;
  float imax = (mx * 0.00001f) / SHUNT_OHMS * 1000.0f;
  LOGF("inasweep: %.1f .. %.1f mA   span %.1f mA", imin, imax, imax - imin);
  if ((imax - imin) < 5.0f)
    logLine("inasweep: span ~0 - either the load really is steady, or the channel is clamped");
  LOGF("inasweep: shunt channel full scale is now %.0f mA", (320.0f / SHUNT_OHMS));
}
static bool inaInit() {
  inaWr16(0x00, INA_CFG_FAST);   // 32V bus, +/-320mV PGA, 12-bit, shunt+bus cont.
  int16_t c = 0;
  if (!inaRd16(0x00, c)) return false;
  // Compare only the fields that decide the MEASUREMENT - bus range (bit 13),
  // PGA gain (12-11) and mode (2-0).  The ADC resolution/averaging nibbles can
  // read back normalised, so an exact-match check is not a safe health test...
  // ...and an exact match against a hardcoded literal is how a wrong gain field
  // silently became "INA219 absent" the moment the constant was corrected.
  const uint16_t MASK = 0x3807;                 // BRNG | GAIN | MODE
  return (((uint16_t)c & MASK) == (INA_CFG_FAST & MASK));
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
// POLLED, not interrupt-driven.  This used to be a CHANGE interrupt, and that is
// what was crashing: a mechanical encoder bounces, so turning it produced bursts
// of interrupts - and an interrupt that lands while core 0 is in its IDLE task
// runs on IDLE0's small stack, which is exactly "Stack canary watchpoint
// triggered (IDLE0)" with "Cache error / MMU entry fault" alongside it.
// Nothing here needs an interrupt: now that the radio work has moved to its own
// task the main loop free-runs at kHz, and a hand-turned encoder produces at most
// a few hundred edges a second.
static void pollEncoder() {
  uint8_t cur = (uint8_t)((gpio_get_level((gpio_num_t)PIN_ENC_A) << 1) |
                           gpio_get_level((gpio_num_t)PIN_ENC_B));
  if (cur == encPrev) return;                    // nothing actually changed
  int8_t d = ENC_TABLE[(encPrev << 2) | cur];
  encPrev = cur;
  if (!d) return;                                // bounce, or a missed edge
  encLastUs = micros();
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
  int32_t d = encAccum; encAccum = 0;            // single core now: no critical section
  // if the burst stopped mid-detent, drop the partial: otherwise one click can
  // need two detents before it registers
  if (encQuad && (micros() - encLastUs) > ENC_STALL_US) encQuad = 0;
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

// ---------------- buzzer ----------------------------------------------------
// The part on GPIO14 (via R28, 100R) is a PASSIVE transducer - the type that
// sits on a little PCB.  It has NO oscillator of its own, so holding the pin at a
// static level only deflects the diaphragm ONCE: that is the single "click" you
// hear, followed by silence.  The old code did exactly that (digitalWrite HIGH,
// delay, digitalWrite LOW).  It needs an AC drive instead, so run it as an LEDC
// square wave.  Driving an *active* buzzer this way is harmless too - it just
// beeps at its own internal frequency - so this is the safe drive for either part.
//
// The tick a button makes is NON-BLOCKING: these handlers run inside loop(), and
// a delay() here would stall the CYD link, the GPS sampler and the console for
// its whole duration.  buzzStart() only ARMS a beep; buzzTick() in loop() ends it.
static uint32_t buzzOffAt = 0;            // millis() when the beep ends (0 = idle)

static void buzzStart(uint16_t freq, uint32_t ms) {
  if (freq < 100)   freq = 100;
  if (freq > 20000) freq = 20000;
  if (!ms) ms = 1;
  ledcWriteTone(PIN_BUZZ, freq);          // 50% duty square wave
  buzzOffAt = millis() + ms;
}

static void buzzStop() { ledcWrite(PIN_BUZZ, 0); buzzOffAt = 0; }

// call from loop(): end an armed beep.  Signed difference, so the millis() wrap
// (~49 days) is handled without a special case.
static void buzzTick() {
  if (buzzOffAt && (int32_t)(millis() - buzzOffAt) >= 0) buzzStop();
}

// the short tick a button makes
static void buzzClick() { buzzStart(BUZZ_CLICK_FREQ, BUZZ_CLICK_MS); }

// console `buzz`: deliberately blocking - it is a self-test you asked for, and
// nothing is waiting on the link while you are typing at the console.
static void buzzTone(uint16_t freq, uint32_t ms) {
  buzzStart(freq, ms);
  delay(ms);
  buzzStop();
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
    if (!raw) { btnPressAt = now; btnLongSent = false; buzzClick(); }  // pressed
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
    if (!raw) { sw2PressAt = now; sw2HoldFired = false; linkPos = 0; sendLine("B:1"); buzzClick(); }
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
#define CHG_PROG_MA   200      // 2 x LTC4054 at 1000/R_PROG (10k) = 100 mA each
// Pack + protection FETs + switch + wiring - i.e. everything between the CELLS
// and this shunt.  That is exactly what the DCIR probe measures (~130 mOhm on
// this board), so it is the right figure to undo the load sag with.
#define BATT_R_PATH_MOHM  130

static void pollBattery() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (now - lastMs < BAT_INTERVAL_MS) return;
  lastMs = now;
  float v, a;
  if (!inaRead(v, a)) return;

  // ---- sag compensation ----------------------------------------------------
  // At the terminals the INA219 sees the OPEN-CIRCUIT voltage minus the drop
  // across the pack's own resistance:   V_terminal = V_ocv - I*R.
  // The battery-% curve is an OCV curve, so a loaded pack reads several percent
  // low (at 0.4 A this is ~50 mV ~= 6% on a 1S).  Add I*R back to get the
  // resting voltage the curve expects.  Only while DISCHARGING: on charge the
  // charger holds the terminal ABOVE OCV and the correction would go the wrong way.
  float vocv = v;
  if (!lastCharging) vocv = v + a * (BATT_R_PATH_MOHM / 1000.0f);

  char b[56];
  // `bat:` is what the CYD's header icon and Info page use, so send the corrected
  // figure there and keep the raw ones in `pwr:`.
  snprintf(b, sizeof(b), "bat:%.2f", vocv);
  sendLine(b);
  //   pwr:<terminal V>,<raw INA219 bus V>,<load mA>,<charging mA>,<sag-corrected V>
  float vraw = v - a * SHUNT_OHMS;
  snprintf(b, sizeof(b), "pwr:%.3f,%.3f,%d,%d,%.3f",
           v, vraw, (int)(a * 1000.0f), lastCharging ? CHG_PROG_MA : 0, vocv);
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
// (the bit-banged receiver that used to live here is gone: UART0 does this now)

static Stream *gpsStream = nullptr;

// ---------------- GPS: bit-banged TX, for u-blox UBX configuration ----------
// NMEA is receive-only, but putting an M6 Neo into power save means TELLING it
// to.  A soft TX is trivial at 9600 (104 us/bit) and only ever used for a few
// short config frames, so it costs nothing at runtime.
#if GPS_UBX_PSM

// UBX: B5 62 <class> <id> <len LE> <payload> <ck_a> <ck_b>.
// The checksum is an 8-bit Fletcher over class,id,len,payload - NOT the sync bytes.
static void ubxSend(uint8_t cls, uint8_t id, const uint8_t *pl, uint8_t n) {
  const uint8_t hdr[6] = { 0xB5, 0x62, cls, id, n, 0 };
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6; i++) { a = (uint8_t)(a + hdr[i]); b = (uint8_t)(b + a); }
  for (int i = 0; i < n; i++) { a = (uint8_t)(a + pl[i]);  b = (uint8_t)(b + a); }
  // A real UART now, so the frame goes out at exactly gpsBaud with proper stop
  // bits - the bit-banged version was only ever approximate.
  Serial0.write(hdr, 6);
  if (n) Serial0.write(pl, n);
  Serial0.write(a); Serial0.write(b);
  Serial0.flush();
}

// UBX-CFG-RATE: measRate = 1000 ms, navRate = 1, timeRef = GPS
static void ubxRate1Hz() {
  const uint8_t p[6] = { 0xE8, 0x03, 0x01, 0x00, 0x01, 0x00 };
  ubxSend(0x06, 0x08, p, sizeof(p));
}
// UBX-CFG-PMS: cyclic tracking (u-blox 6 "aggressive with 1 Hz")
static void ubxPsmCyclic() {
  const uint8_t p[9] = { 0x00, 0x00, 0x00, 0x00,
                         0x03,                    // powerSetupValue
                         0xE8, 0x03,              // period 1000 ms
                         0xC8, 0x00 };            // onTime 200 ms
  ubxSend(0x06, 0x86, p, sizeof(p));
}
// UBX-CFG-CFG.  The payload is TWELVE bytes - clearMask / saveMask / loadMask -
// and this used to be sent with a length of 0, which is a MALFORMED message: a
// u-blox parser takes the length field at face value, and a frame whose length
// disagrees with its id is exactly the kind of thing that desyncs the receiver's
// parser mid-stream.  A desynced parser does not have to stay harmless either -
// the following bytes get consumed as some other message's payload, and if they
// happen to read as CFG-PRT (06 00) the module can come out of it on a DIFFERENT
// BAUD, which is the "bytes arrive but the NMEA is garbage" symptom exactly.
// saveMask 0xFFFF saves the standard categories (ioPort..rxmConf), so this still
// does what the old comment claimed it did - put the power-save settings in flash.
static void ubxSave() {
  const uint8_t p[12] = { 0x00, 0x00, 0x00, 0x00,      // clearMask: nothing
                          0xFF, 0xFF, 0x00, 0x00,      // saveMask:  ioPort..rxmConf
                          0x00, 0x00, 0x00, 0x00 };    // loadMask:  nothing
  ubxSend(0x06, 0x09, p, sizeof(p));
}
#endif

// Runtime kill switch, so a module that objects to being reconfigured can be left
// alone without a rebuild (`gps psm off`).
static bool gpsPsmOn = true;

static void gpsApplyPsm() {
#if GPS_UBX_PSM
  if (!gpsPsmOn) { logLine("GPS: UBX power-save is OFF at runtime - `gps psm on` to re-enable"); return; }
  logLine("GPS: UBX -> 1 Hz rate + power-save cyclic + save");
  ubxRate1Hz();   delay(150);
  ubxPsmCyclic(); delay(150);
  ubxSave();      delay(150);
  logLine("GPS: power save applied (module keeps it after a power cycle)");
#else
  logLine("GPS: UBX power-save disabled at build time (GPS_UBX_PSM 0)");
#endif
}

static void gpsOn() {
  if (gpsStream) { logLine("GPS already on"); return; }
  // UART0, routed onto the GPS pins through the GPIO MATRIX.  A UART is not tied
  // to its default pins, so the pins were never the problem here - the PERIPHERAL
  // was, and UART0 is the one we can afford to hand over (its default 43/44 pins
  // are the DEBUG2 header, so that console mirror goes silent and the console is
  // the J1 USB port).
  //
  // Why this is worth the trade: a hardware UART samples at the true baud with
  // real 16x oversampling, and it cannot be preempted half way through a bit. The
  // bit-banged sampler was a busy-waiting task on core 0 - the same core as the
  // radio and telemetry tasks - so between its own timing error and their
  // preemption it never had a chance on a continuous 9600 NMEA stream.
  Serial0.begin((uint32_t)gpsBaud, SERIAL_8N1, GPS_RX, GPS_TX);
  gpsStream = &Serial0;
  // Tell the module to be cheap: 1 Hz nav rate, cyclic power save, save-to-flash.
  // Now that the TX is real, the config frames are exact - and anything the module
  // sends while we are transmitting waits in the UART's own RX FIFO.
  gpsApplyPsm();
  LOGF("GPS on UART0: RX GPIO%d TX GPIO%d at %d baud (console is USB-only now)",
       GPS_RX, GPS_TX, (int)gpsBaud);
}
static void gpsOff() {
  if (!gpsStream) { logLine("GPS already off"); return; }
  Serial0.end();                                  // releases GPIO39/40
  gpsStream = nullptr;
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
//   msh:node,<num>,<short>,<snr>,<hop>,<fav>,<long>,<bat>,<volt>   one node per line
//   msh:end,<n>                   end of the node list
// <long>, <bat> and <volt> are LAST so the line stays additive: a CYD that does not
// know a field just reads the ones it expects.  <bat> = 0 means "not reported" (a
// mains node, or one whose DeviceMetrics we never saw), so 0 is shown as "-".
// <volt> is 0.00 when unknown.  The CYD shows <long> + <short> in the list and
// keeps <num> for the detail screen only - hex ids are not for reading in a list.
struct MshNode { uint32_t num; char name[7]; char lname[25]; float snr, volt;
                 uint8_t hop, fav, bat; };
static MshNode mshNodes[32];
static int     mshNodeCount = 0;
static char    mshFw[24]    = "";
static bool    mshReady     = false;         // a PhoneAPI client session is live
static bool    mshBtDone    = false;         // BT-off sent for THIS modem session
static uint32_t mshNonce    = 1;             // echoed back in config_complete_id
static uint32_t mshMyNum    = 0;             // our own node number
static int      mshSentCount = -1;           // node count last pushed to the CYD

static void mshBoot(const char *stage) {
  char b[40];
  snprintf(b, sizeof(b), "msh:boot,%s", stage);
  sendLine(b);
}

// the whole DB the CYD wants: info line, one node per line, then end
static void mshFlushDb(uint32_t myNum, unsigned dbCount) {
  char b[112];
  snprintf(b, sizeof(b), "msh:info,%08x,%s,%u", (unsigned)myNum, mshFw, dbCount);
  sendLine(b);
  for (int i = 0; i < mshNodeCount; i++) {
    snprintf(b, sizeof(b), "msh:node,%08x,%.6s,%.1f,%u,%u,%.24s,%u,%.2f",
             (unsigned)mshNodes[i].num, mshNodes[i].name,
             mshNodes[i].snr, (unsigned)mshNodes[i].hop, (unsigned)mshNodes[i].fav,
             mshNodes[i].lname, (unsigned)mshNodes[i].bat, mshNodes[i].volt);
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
    // A FRESH nonce each handshake: the device echoes it in config_complete_id,
    // and a repeated nonce can leave a client looking already-configured.
    // Built by hand (not with pvPut, which is defined further down): the nonce is
    // kept < 128 so field 3 + value is exactly two bytes, as before.
    uint32_t nonce = mshNonce;
    mshNonce = (mshNonce >= 127) ? 1 : mshNonce + 1;
    uint8_t fr[8]; int k = 0;
    fr[k++] = 0x94; fr[k++] = 0xC3; fr[k++] = 0x00; fr[k++] = 0x02;
    fr[k++] = 0x18;                             // ToRadio.want_config_id, varint
    fr[k++] = (uint8_t)nonce;
    LOGF("proto: -> ToRadio.want_config_id=%u", (unsigned)nonce);
    mshBoot("config");                             // CYD: reading config ...
    Serial2.write(fr, k);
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
                // Meshtastic User: 2 = long_name, 3 = short_name
                if (uw == 2 && uf == 2)      pbString(buf, ue, j, n.lname, sizeof(n.lname));
                else if (uw == 2 && uf == 3) pbString(buf, ue, j, n.name,  sizeof(n.name));
                else if (!pbSkip(buf, ue, j, uw)) break;
              }
              i = ue;
            } else if (wire == 2 && fn == 6) {              // device_metrics
              // Meshtastic DeviceMetrics: 1 = battery_level (%), 2 = voltage (V,
              // float).  Guarded on wire==2 AND a sane range, so a field 6 that
              // means something else in another firmware build cannot be misread
              // as telemetry - we simply get nothing instead of nonsense.
              uint32_t L = pbVarint(buf, len, i);
              int de = i + (int)L; if (de > len) break;
              int j = i;
              while (j < de) {
                uint32_t dt = pbVarint(buf, de, j);
                uint8_t  dw = dt & 7; uint32_t df = dt >> 3;
                if      (dw == 0 && df == 1) { uint32_t v = pbVarint(buf, de, j); if (v <= 100) n.bat = (uint8_t)v; }
                else if (dw == 5 && df == 2) {
                  float f = 0;
                  if (j + 4 <= de) memcpy(&f, buf + j, 4);
                  if (f >= 2.0f && f <= 30.0f) n.volt = f;
                  j += 4;
                }
                else if (!pbSkip(buf, de, j, dw)) break;
              }
              i = de;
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
  // A client session is live ONLY once the device said the config is complete -
  // that is the flag that stops every later refresh from re-handshaking.
  mshReady = done || gotMy;
  if (gotMy) mshMyNum = myNum;
  mshSentCount = mshNodeCount;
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

// defined with the messaging helpers further down
static void c3Heartbeat();
static void c3SendAdminBt(bool on);
static int  mshPump(uint32_t windowMs);

static void c3MeshRequest() {
  if (c3MeshAt && (uint32_t)(millis() - c3MeshAt) < C3_MESH_MIN_MS) return;   // too soon

  // ALREADY a live client?  Then do NOT hand-shake again.  Meshtastic only dumps
  // the config when the client's config version changes, so a second
  // `want_config` produces no config_complete and the caller waits out its whole
  // window - which is exactly the "stuck on opening the proto link ..." freeze.
  // A refresh just drains what the radio is already pushing.
  if (mshReady) {
    c3MeshAt = millis();
    c3Heartbeat();
    mshPump(400);
    char b[64];
    snprintf(b, sizeof(b), "msh:info,%08x,%s,%d", (unsigned)mshMyNum, mshFw, mshNodeCount);
    sendLine(b);
    snprintf(b, sizeof(b), "msh:end,%d", mshNodeCount);
    sendLine(b);
    mshBoot("ready");
    logLine("mesh: live client - drained the stream (no re-handshake needed)");
    return;
  }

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

// --------------------------------------------------------------------------
// Meshtastic messaging over the proto link
// --------------------------------------------------------------------------
// Send:  ToRadio.packet = MeshPacket{ to, channel, decoded = Data{portnum = 1
//        (TEXT_MESSAGE_APP), payload = text}, id, want_ack }.
//        Every layer is length-delimited, so the innermost message is built
//        first and its length is fed outward.
// Recv:  FromRadio.packet -> MeshPacket -> Data.portnum 1 (TEXT_MESSAGE_APP)
//        is forwarded to the CYD as `msg:<from>,<text>`; portnum 5 (ROUTING_APP)
//        is a delivery ack, forwarded as `msgsent:<to>,<ok|err>`.
static int pvPut(uint8_t *b, int i, uint32_t v) {
  while (v >= 0x80) { b[i++] = (uint8_t)(v | 0x80); v >>= 7; }
  b[i++] = (uint8_t)v;
  return i;
}

// 0x94 0xC3 + big-endian length + payload - the StreamAPI framing (see c3ReadFrame)
static void c3WriteFrame(const uint8_t *pl, int n) {
  if (n <= 0 || n > 512) return;
  uint8_t hdr[4] = { 0x94, 0xC3, (uint8_t)(n >> 8), (uint8_t)(n & 0xFF) };
  Serial2.write(hdr, 4);
  Serial2.write(pl, n);
  Serial2.flush();
}

// ToRadio.heartbeat{} - keeps the PhoneAPI client slot alive
static void c3Heartbeat() {
  uint8_t b[4]; int i = 0;
  i = pvPut(b, i, (7 << 3) | 2);        // field 7, length-delimited
  i = pvPut(b, i, 0);                   // empty Heartbeat
  c3WriteFrame(b, i);
}

// fixed32 (wire type 5) - 4 bytes little-endian.  MeshPacket.from/to/id are
// declared fixed32 in mesh.proto, NOT uint32, so they must NOT be varints: the
// device decodes with nanopb, which is strict about wire types and drops the
// whole ToRadio.packet when they disagree.
static int pvPutFixed32(uint8_t *b, int i, uint32_t v) {
  b[i++] = (uint8_t)(v & 0xFF);
  b[i++] = (uint8_t)((v >> 8) & 0xFF);
  b[i++] = (uint8_t)((v >> 16) & 0xFF);
  b[i++] = (uint8_t)((v >> 24) & 0xFF);
  return i;
}

// a 30-bit rolling packet id (Meshtastic's own ids are 30-bit); no RNG dep
static uint32_t mshPktId() {
  static uint32_t s = 0;
  if (!s) s = micros() ^ 0x5A5A1234u;
  s = s * 1664525u + 1013904223u;
  return s & 0x3FFFFFFFu;
}

static bool c3SendText(uint32_t to, const char *text) {
  size_t tl = strlen(text);
  if (tl > 180) tl = 180;
  if (!tl) return false;

  uint8_t data[200]; int d = 0;
  d = pvPut(data, d, (1 << 3) | 0); d = pvPut(data, d, 1);            // Data.portnum = 1
  d = pvPut(data, d, (2 << 3) | 2); d = pvPut(data, d, (uint32_t)tl); // Data.payload
  memcpy(data + d, text, tl); d += (int)tl;

  uint8_t pkt[260]; int p = 0;
  // from/to/id are fixed32 (wire 5).  channel is uint32 (wire 0).  Getting the
  // wire type wrong here is invisible locally but the device rejects the packet,
  // so nothing ever goes out on the mesh.
  p = pvPut(pkt, p, (2 << 3) | 5);  p = pvPutFixed32(pkt, p, to);     // MeshPacket.to   (fixed32)
  p = pvPut(pkt, p, (3 << 3) | 0);  p = pvPut(pkt, p, 0);             // channel 0       (uint32)
  p = pvPut(pkt, p, (4 << 3) | 2);  p = pvPut(pkt, p, (uint32_t)d);   // decoded = Data
  memcpy(pkt + p, data, d); p += d;
  p = pvPut(pkt, p, (6 << 3) | 5);  p = pvPutFixed32(pkt, p, mshPktId());  // id         (fixed32)
  p = pvPut(pkt, p, (10 << 3) | 0); p = pvPut(pkt, p, 1);             // want_ack        (bool)

  uint8_t pl[300]; int i = 0;
  i = pvPut(pl, i, (1 << 3) | 2); i = pvPut(pl, i, (uint32_t)p);      // ToRadio.packet
  memcpy(pl + i, pkt, p); i += p;
  c3WriteFrame(pl, i);
  return true;
}

// one FromRadio.packet -> `msg:` / `msgsent:` for the CYD.  Returns true if it
// was a message we forwarded.
// DeviceMetrics -> battery % / volts.  Shared by the NodeInfo path and by a
// telemetry packet that carries device_metrics, and range-guarded for the same
// reason: a wrong guess must yield nothing, never a plausible-looking number.
static void mshDecDeviceMetrics(const uint8_t *p, int n, uint8_t &bat, float &volt) {
  int i = 0;
  while (i < n) {
    uint32_t t = pbVarint(p, n, i);
    uint8_t  w = t & 7; uint32_t f = t >> 3;
    if      (w == 0 && f == 1) { uint32_t v = pbVarint(p, n, i); if (v <= 100) bat = (uint8_t)v; }
    else if (w == 5 && f == 2) {
      float x = 0;
      if (i + 4 <= n) memcpy(&x, p + i, 4);
      if (x >= 2.0f && x <= 30.0f) volt = x;
      i += 4;
    }
    else if (!pbSkip(p, n, i, w)) break;
  }
}

static bool c3DecodePacket(const uint8_t *buf, int len) {
  int i = pbMsgStart(buf, len, 1);             // skip the outer field length
  uint32_t from = 0, to = 0;
  int      pn = -1, plen = 0;
  uint8_t  pay[200]; pay[0] = 0;

  while (i < len) {
    uint32_t tag = pbVarint(buf, len, i);
    uint8_t  w = tag & 7; uint32_t f = tag >> 3;
    if (w == 0) {
      uint32_t v = pbVarint(buf, len, i);
      // (from/to are fixed32 - handled in the w == 5 branch below)
      (void)v;
    } else if (w == 5) {                       // fixed32: from / to / id / rx_snr
      uint32_t v = 0;
      if (i + 4 <= len)
        v = (uint32_t)buf[i] | ((uint32_t)buf[i + 1] << 8) |
            ((uint32_t)buf[i + 2] << 16) | ((uint32_t)buf[i + 3] << 24);
      if (f == 1) from = v;                    // MeshPacket.from (fixed32)
      if (f == 2) to   = v;                    // MeshPacket.to   (fixed32)
      i += 4;
    } else if (w == 2 && f == 4) {             // decoded = Data
      uint32_t L = pbVarint(buf, len, i);
      int e = i + (int)L; if (e > len) break;
      while (i < e) {
        uint32_t t2 = pbVarint(buf, e, i);
        uint8_t  w2 = t2 & 7; uint32_t f2 = t2 >> 3;
        if (w2 == 0 && f2 == 1) pn = (int)pbVarint(buf, e, i);        // portnum
        else if (w2 == 2 && f2 == 2) {                                // payload
          uint32_t PL = pbVarint(buf, e, i);
          if (i + (int)PL <= e) {
            plen = (PL < sizeof(pay) - 1) ? (int)PL : (int)sizeof(pay) - 1;
            memcpy(pay, buf + i, plen);
          }
          pay[plen] = 0;
          i += (int)PL;
        } else if (!pbSkip(buf, e, i, w2)) { i = e; break; }
      }
      i = e;
    } else if (!pbSkip(buf, len, i, w)) break;
  }

  char b[260];
  if (pn == 1 && plen > 0) {                   // TEXT_MESSAGE_APP
    pay[plen] = 0;
    snprintf(b, sizeof(b), "msg:%08x,%s", (unsigned)from, (char *)pay);
    sendLine(b);
    return true;
  }
  if (pn == 5) {                               // ROUTING_APP = a delivery ack
    int k = 0, err = 0;
    while (k < plen) {                         // Routing.error_reason is field 3
      uint32_t t = pbVarint(pay, plen, k);
      uint8_t  w3 = t & 7; uint32_t f3 = t >> 3;
      if (w3 == 0) { uint32_t v = pbVarint(pay, plen, k); if (f3 == 3) err = (int)v; }
      else if (!pbSkip(pay, plen, k, w3)) break;
    }
    snprintf(b, sizeof(b), "msgsent:%08x,%s", (unsigned)to, err == 0 ? "ok" : "err");
    sendLine(b);
    return true;
  }
  if (pn == 67 && plen > 0) {                  // TELEMETRY_APP
    // Telemetry{ time=1, device_metrics=2, environment_metrics=3, ... } - the
    // sensors you actually want (temperature / humidity / pressure) ride in the
    // EnvironmentMetrics submessage, which does NOT appear in NodeInfo at all;
    // this packet is the only place they arrive.
    int k = 0;
    while (k < plen) {
      uint32_t t = pbVarint(pay, plen, k);
      uint8_t  w = t & 7; uint32_t f = t >> 3;
      if (w == 2 && (f == 2 || f == 3)) {
        uint32_t L = pbVarint(pay, plen, k);
        int e = k + (int)L; if (e > plen) break;
        if (f == 3) {                                     // EnvironmentMetrics
          float tf = 0, hf = 0, pf = 0; bool any = false;
          int j = k;
          while (j < e) {
            uint32_t t2 = pbVarint(pay, e, j);
            uint8_t  w2 = t2 & 7; uint32_t f2 = t2 >> 3;
            if (w2 == 5 && f2 >= 1 && f2 <= 3) {          // 1 temp C, 2 rh %, 3 hPa
              float x = 0; if (j + 4 <= e) memcpy(&x, pay + j, 4); j += 4;
              if (f2 == 1) { tf = x; any = true; }
              if (f2 == 2) { hf = x; any = true; }
              if (f2 == 3) { pf = x; any = true; }
            } else if (!pbSkip(pay, e, j, w2)) break;
          }
          if (any) {
            snprintf(b, sizeof(b), "msh:env,%08x,%.1f,%.0f,%.0f",
                     (unsigned)from, tf, hf, pf);
            sendLine(b);
            return true;
          }
        } else {                                          // device_metrics
          uint8_t bat = 0; float volt = 0;
          mshDecDeviceMetrics(pay + k, (int)L, bat, volt);
          if (bat || volt > 0.0f) {
            for (int q = 0; q < mshNodeCount; q++)
              if (mshNodes[q].num == from) {
                if (bat)          mshNodes[q].bat  = bat;
                if (volt > 0.0f)  mshNodes[q].volt = volt;
                break;
              }
            snprintf(b, sizeof(b), "msh:tele,%08x,%u,%.2f",
                     (unsigned)from, (unsigned)bat, volt);
            sendLine(b);
            return true;
          }
        }
        k = e;
      } else if (!pbSkip(pay, plen, k, w)) break;
    }
    return false;
  }
  return false;
}

// ==========================================================================
// Continuous client pump - this is what makes RX and auto-refresh work
// ==========================================================================
// Once Meshtastic has streamed the config (config_complete) the PhoneAPI keeps
// pushing to us for as long as we hold the client slot open: new `packet`s (mesh
// messages) and `node_info` updates (nodes heard).  The old code only listened
// during a 4 s handshake window, so a message arriving at any other moment was
// never seen, and the node DB only changed when someone pressed refresh.

// upsert one NodeInfo and push it straight to the CYD (no full re-flush, so the
// CYD's list grows in place and its selection does not jump)
static void mshUpsertNode(uint32_t num, const char *name, const char *lname,
                          float snr, uint8_t hop, uint8_t fav,
                          uint8_t bat, float volt) {
  int idx = -1;
  for (int i = 0; i < mshNodeCount; i++) if (mshNodes[i].num == num) { idx = i; break; }
  if (idx < 0) { if (mshNodeCount >= 32) return; idx = mshNodeCount++; }
  MshNode &n = mshNodes[idx];
  n.num = num;
  if (name  && *name)  { strncpy(n.name,  name,  sizeof(n.name)  - 1); n.name[sizeof(n.name) - 1] = 0; }
  if (lname && *lname) { strncpy(n.lname, lname, sizeof(n.lname) - 1); n.lname[sizeof(n.lname) - 1] = 0; }
  n.snr = snr; n.hop = hop; n.fav = fav;
  // Only overwrite the metrics when this update actually carried them: a later
  // node_info can arrive with the user block but no DeviceMetrics, and we do not
  // want that to wipe a battery reading we already had.
  if (bat)  n.bat  = bat;
  if (volt > 0.0f) n.volt = volt;
  char b[112];
  snprintf(b, sizeof(b), "msh:node,%08x,%.6s,%.1f,%u,%u,%.24s,%u,%.2f",
           (unsigned)n.num, n.name, n.snr, (unsigned)n.hop, (unsigned)n.fav,
           n.lname, (unsigned)n.bat, n.volt);
  sendLine(b);
}

// read frames for a short window, forwarding messages / nodes / our own id.
// Returns how many frames were handled.
static int mshPump(uint32_t windowMs) {
  uint8_t buf[512];
  int got = 0;
  uint32_t end = millis() + windowMs;
  while ((int32_t)(millis() - end) < 0) {
    int len = c3ReadFrame(buf, sizeof(buf), 120);
    if (len <= 0) continue;
    got++;
    uint8_t f = buf[0] >> 3;
    if (f == 2) {                                  // packet -> a mesh message
      c3DecodePacket(buf, len);
    } else if (f == 4) {                           // node_info -> the node DB
      char nm[8] = ""; char ln[25] = ""; uint32_t num = 0; float snr = 0;
      uint8_t hop = 0, fav = 0, bat = 0; float volt = 0;
      int i = pbMsgStart(buf, len, 1);
      while (i < len) {
        uint32_t tag = pbVarint(buf, len, i);
        uint8_t  w = tag & 7; uint32_t fn = tag >> 3;
        if      (w == 5 && fn == 4) { if (i + 4 <= len) memcpy(&snr, buf + i, 4); i += 4; }
        else if (w == 0 && fn == 1)  num  = pbVarint(buf, len, i);
        else if (w == 0 && fn == 9)  hop  = (uint8_t)pbVarint(buf, len, i);
        else if (w == 0 && fn == 10) fav  = (uint8_t)(pbVarint(buf, len, i) ? 1 : 0);
        else if (w == 2 && fn == 2) {              // user.short_name
          uint32_t L = pbVarint(buf, len, i);
          int ue = i + (int)L; if (ue > len) break;
          int j = i;
          while (j < ue) {
            uint32_t ut = pbVarint(buf, ue, j);
            uint8_t  uw = ut & 7; uint32_t uf = ut >> 3;
            if (uw == 2 && uf == 2)      pbString(buf, ue, j, ln, sizeof(ln));   // long_name
            else if (uw == 2 && uf == 3) pbString(buf, ue, j, nm, sizeof(nm));   // short_name
            else if (!pbSkip(buf, ue, j, uw)) break;
          }
          i = ue;
        } else if (w == 2 && fn == 6) {            // device_metrics -> battery/volts
          uint32_t L = pbVarint(buf, len, i);
          int de = i + (int)L; if (de > len) break;
          int j = i;
          while (j < de) {
            uint32_t dt = pbVarint(buf, de, j);
            uint8_t  dw = dt & 7; uint32_t df = dt >> 3;
            if      (dw == 0 && df == 1) { uint32_t v = pbVarint(buf, de, j); if (v <= 100) bat = (uint8_t)v; }
            else if (dw == 5 && df == 2) {
              float f = 0;
              if (j + 4 <= de) memcpy(&f, buf + j, 4);
              if (f >= 2.0f && f <= 30.0f) volt = f;
              j += 4;
            }
            else if (!pbSkip(buf, de, j, dw)) break;
          }
          i = de;
        } else if (!pbSkip(buf, len, i, w)) break;
      }
      if (num) mshUpsertNode(num, nm, ln, snr, hop, fav, bat, volt);
    } else if (f == 3) {                           // my_info -> our own number
      int i = pbMsgStart(buf, len, 1);
      while (i < len) {
        uint32_t tag = pbVarint(buf, len, i);
        uint8_t  w = tag & 7; uint32_t fn = tag >> 3;
        if (w == 0) { uint32_t v = pbVarint(buf, len, i); if (fn == 1) mshMyNum = v; }
        else if (!pbSkip(buf, len, i, w)) break;
      }
    } else if (f == 7) {                           // config_complete_id
      if (!mshReady) {
        mshReady = true;
        // The modem has just finished coming up, so put ITS Bluetooth away by
        // default - BLE advertising is one of the biggest draws on the CCT62 and
        // this board has no use for it.  Sent once per modem session, and only
        // after the client is configured so the admin message is accepted; the
        // radio persists it to flash, so it stays off across modem reboots.
        if (mshMyNum && !mshBtDone) {
          c3SendAdminBt(false);
          mshBtDone = true;
          logLine("msh: modem up - Bluetooth disabled by default (admin set_config)");
        }
      }
    }
  }
  if (got && mshNodeCount != mshSentCount) {       // keep the CYD's count honest
    mshSentCount = mshNodeCount;
    char b[24];
    snprintf(b, sizeof(b), "msh:end,%d", mshNodeCount);
    sendLine(b);
  }
  return got;
}

// heartbeat + read the FromRadio stream for a window, forwarding any packets
static int c3PollMsgs(uint32_t windowMs) {
  c3Heartbeat();
  uint8_t buf[512];
  int got = 0;
  uint32_t end = millis() + windowMs;
  while ((int32_t)(millis() - end) < 0) {
    int len = c3ReadFrame(buf, sizeof(buf), 250);
    if (len <= 0) continue;
    if ((buf[0] >> 3) == 2 && c3DecodePacket(buf, len)) got++;
  }
  return got;
}

// open a client session if we do not have one (the PhoneAPI only accepts
// ToRadio.packet once a client has completed want_config)
static void mshEnsureSession() {
  if (mshReady) return;
  logLine("msh: opening a client session (want_config) ...");
  c3Proto(4000, false);
}

// CYD:  msgsend:<hexnum>,<text>
static void cmdMsgSend(const char *a) {
  if (!a || !*a) { logLine("usage: msgsend:<hexnum>,<text>"); return; }
  const char *c = strchr(a, ',');
  if (!c) { logLine("usage: msgsend:<hexnum>,<text>"); return; }
  uint32_t to = (uint32_t)strtoul(a, NULL, 16);
  mshEnsureSession();
  if (c3SendText(to, c + 1)) {
    LOGF("msh: -> text to %08x (%u chars)", (unsigned)to, (unsigned)strlen(c + 1));
    c3PollMsgs(800);                           // give the ack a chance to land
  } else {
    logLine("msh: refused - empty text");
  }
}

// CYD:  mshpoll  (read anything queued for us)
static void cmdMsgPoll() {
  mshEnsureSession();
  int n = mshPump(800);
  LOGF("msh: poll done - %d frame(s)", n);
}

// ---- Meshtastic Bluetooth on/off via an ADMIN message ----------------------
// Layout verified against firmware 2.7.26's protobufs:
//   PortNum.ADMIN_APP = 6
//   AdminMessage.set_config = 34      (a Config)
//   Config.bluetooth        = 7       (a BluetoothConfig)
//   BluetoothConfig.enabled = 1       (bool)
// It goes out as a MeshPacket addressed to OUR OWN node, so the radio handles it
// locally (same thing the phone app does when you flip the switch).
static void c3SendAdminBt(bool on) {
  uint8_t bt[4]; int b = 0;
  b = pvPut(bt, b, (1 << 3) | 0); b = pvPut(bt, b, on ? 1 : 0);        // enabled (bool)
  uint8_t cfg[16]; int c = 0;
  c = pvPut(cfg, c, (7 << 3) | 2); c = pvPut(cfg, c, (uint32_t)b);     // Config.bluetooth
  memcpy(cfg + c, bt, b); c += b;
  uint8_t adm[24]; int a = 0;
  a = pvPut(adm, a, (34 << 3) | 2); a = pvPut(adm, a, (uint32_t)c);    // set_config
  memcpy(adm + a, cfg, c); a += c;
  uint8_t data[40]; int d = 0;
  d = pvPut(data, d, (1 << 3) | 0); d = pvPut(data, d, 6);             // Data.portnum
  d = pvPut(data, d, (2 << 3) | 2); d = pvPut(data, d, (uint32_t)a);   // Data.payload
  memcpy(data + d, adm, a); d += a;

  uint8_t pkt[80]; int p = 0;
  p = pvPut(pkt, p, (2 << 3) | 5);  p = pvPutFixed32(pkt, p, mshMyNum);  // to = ourselves
  p = pvPut(pkt, p, (3 << 3) | 0);  p = pvPut(pkt, p, 0);                // channel 0
  p = pvPut(pkt, p, (4 << 3) | 2);  p = pvPut(pkt, p, (uint32_t)d);      // decoded
  memcpy(pkt + p, data, d); p += d;
  p = pvPut(pkt, p, (6 << 3) | 5);  p = pvPutFixed32(pkt, p, mshPktId()); // id
  p = pvPut(pkt, p, (10 << 3) | 0); p = pvPut(pkt, p, 1);                 // want_ack

  uint8_t pl[100]; int i = 0;
  i = pvPut(pl, i, (1 << 3) | 2); i = pvPut(pl, i, (uint32_t)p);          // ToRadio.packet
  memcpy(pl + i, pkt, p); i += p;
  c3WriteFrame(pl, i);
}

static void cmdMshBt(const char *arg) {
  bool on = (arg && (!strcmp(arg, "on") || !strcmp(arg, "1")));
  mshEnsureSession();
  if (!mshMyNum) { logLine("mshbt: no node number yet - start Meshtastic first"); return; }
  c3SendAdminBt(on);
  LOGF("mshbt: set_config bluetooth.enabled=%d -> node %08x", on ? 1 : 0, (unsigned)mshMyNum);
  c3PollMsgs(900);                     // let the result / ack come back
  logLine("mshbt: sent - Meshtastic applies it and may restart the radio");
}

// `mshdbg [secs]` - print EVERY FromRadio frame the radio sends us for the
// window, not just the ones we forward.  This is the tool for "send/receive does
// not work": it shows whether the radio is streaming to us at all, and what it
// is streaming.
static void cmdMshDbg(const char *a) {
  uint32_t secs = (a && *a) ? (uint32_t)atoi(a) : 5;
  if (secs < 1)  secs = 1;
  if (secs > 30) secs = 30;
  mshEnsureSession();
  c3Heartbeat();
  LOGF("mshdbg: every FromRadio frame for %us ...", (unsigned)secs);
  uint8_t buf[512];
  int n = 0, msgs = 0;
  uint32_t end = millis() + secs * 1000;
  while ((int32_t)(millis() - end) < 0) {
    int len = c3ReadFrame(buf, sizeof(buf), 250);
    if (len <= 0) continue;
    n++;
    uint8_t f = buf[0] >> 3;
    LOGF("  frame[%d] field=%-16s len=%d", n, c3ProtoName(f), len);
    if (f == 2 && c3DecodePacket(buf, len)) msgs++;
  }
  LOGF("mshdbg: %d frame(s), %d message(s) forwarded", n, msgs);
  if (!n) {
    logLine("mshdbg: NOTHING came back - the radio is not streaming to us.");
    logLine("        check `ct62 mon on` for the radio's own view, and that a");
    logLine("        client session opened (the log above should say so).");
  }
}

// The radio work runs on ITS OWN CORE - see msh_task.h.  cmdC3() is defined
// further down, so forward-declare it for the task.
static void cmdC3(const char *arg);
#include "msh_task.h"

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

  LOGF("!! IO Guru Meditation!  %s, core %s, crash x%u", word, core, (unsigned)crashCount);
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
  logLine("  gps raw hex         the same dump as hex - shows a baud vs a dropped byte");
  logLine("  gps baud <rate>     set the software-uart baud (4800..115200) - no rebuild");
  logLine("  gps psm [on|off]    re-send / disable the u-blox power-save config");
  logLine("  cpu [mhz]           show or set the core clock (40 MHz by default)");
  logLine("  radio               report both radios; stops BT if it is running");
  logLine("  led1|led2 on|off|pulse[:n]");
  logLine("  buzz [ms] [freq]    buzzer test - passive part, LEDC square wave");
  logLine("                      (the buttons tick @ 4096 Hz on each press)");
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
// gps on         hand UART2 to the GPS   (gpsBaud, RX 40 / TX 39)
// gps baud N     set that baud at runtime (4800..115200) - no rebuild
// gps off        hand UART2 back to the CT62 (115200, RX 16 / TX 15)
// gps raw        dump whatever the GPS UART is producing, for 5 s
static void cmdGpsRaw(bool hex) {
  if (!gpsStream) { logLine("the GPS does not own UART2 - run `gps on` first"); return; }
  if (hex) logLine("hex dump of the GPS UART for 5 s - a clean stream shows 24 47 ('$G')");
  else     logLine("dumping the GPS UART raw for 5 s - you want $..GGA / $..RMC lines");
  uint32_t bytes = 0, lines = 0, dollars = 0, printed = 0, dumped = 0;
  char line[128]; size_t n = 0;
  char hx[96]; int hn = 0; hx[0] = 0;
  const uint32_t t0 = millis();
  while (millis() - t0 < 5000) {
    while (gpsStream->available() > 0) {
      const uint8_t c = (uint8_t)gpsStream->read();
      bytes++;
      if (c == '$') dollars++;
      if (hex) {
        // 24 columns a line.  This is what tells the two failure modes apart:
        //   BAUD mismatch  -> 24 47 ('$G') never appears anywhere in the dump
        //   DROPPED bytes  -> the letters are right but 24 47 is missing in places
        // ...and a fix for the drop bug shows 24 47 50 47 47 41 ("$GPGGA") intact.
        hn += snprintf(hx + hn, sizeof(hx) - (size_t)hn, "%02X ", c);
        dumped++;
        if ((dumped % 24) == 0 || hn > (int)sizeof(hx) - 4) { LOGF("  %s", hx); hx[0] = 0; hn = 0; }
      } else if (c == '\n' || c == '\r') {
        if (n) { line[n] = 0; if (printed < 12) { LOGF("  |%s", line); printed++; } n = 0; lines++; }
      } else if (n < sizeof(line) - 1) {
        line[n++] = (char)c;
      } else {
        n = 0;
      }
    }
    delay(1);
  }
  if (hex && hn) LOGF("  %s", hx);
  LOGF("%lu bytes / %lu lines / %lu '$' in 5 s at %d baud",
       (unsigned long)bytes, (unsigned long)lines, (unsigned long)dollars, (int)gpsBaud);
  if (!bytes) {
    logLine("VERDICT: nothing at all on GPIO40. The module is not on this header, or the 5V");
    logLine("  rail is off / just power-cycled it (DCIR toggles that rail - see the note at");
    logLine("  the top), or it is wired the other way round. Meter GPIO40: it should idle");
    logLine("  near 3.3V and twitch as NMEA arrives.");
  } else if (!dollars) {
    logLine("VERDICT: bytes arriving but no '$' - almost certainly the wrong BAUD.");
    logLine("  Find it live - no rebuild:  gps baud 38400   (or 4800/19200/57600/115200)");
  } else {
    logLine("VERDICT: real NMEA is arriving. If `gps` still says no fix, the module simply");
    logLine("  has no lock yet - that needs sky and 30 s+ after a cold start.");
  }
}
static void cmdGps(const char *arg) {
  if      (!strcmp(arg, "on"))  { gpsOn(); }
  else if (!strcmp(arg, "off")) { gpsOff(); }
  else if (!strcmp(arg, "psm")) { gpsApplyPsm(); return; }   // re-send the UBX power-save config
  else if (!strcmp(arg, "psm off")) { gpsPsmOn = false; logLine("GPS: UBX power-save OFF - the module keeps whatever it has"); return; }
  else if (!strcmp(arg, "psm on"))  { gpsPsmOn = true; gpsApplyPsm(); return; }
  else if (!strcmp(arg, "raw")) { cmdGpsRaw(false); return; }
  else if (!strcmp(arg, "raw hex")) { cmdGpsRaw(true); return; }
  else if (!strncmp(arg, "baud", 4)) {
    const char *v = arg + 4;
    while (*v == ' ') v++;
    const long b = atol(v);
    if (b >= 1200 && b <= 115200) {
      gpsBaud = (uint32_t)b;
      if (gpsStream) Serial0.updateBaudRate(gpsBaud);   // live, on a real UART
      LOGF("GPS: baud -> %ld - applied live, so just run `gps raw`.", b);
    } else {
      LOGF("GPS: baud is %lu - usage: gps baud 4800|9600|19200|38400|57600|115200",
           (unsigned long)gpsBaud);
    }
    return;
  }

  if (gpsStream) {
    if (fixSent) LOGF("GPS %s   (updated %.1f s ago)", lastGps, (millis() - lastFixMs) / 1000.0f);
    else LOGF("GPS: no fix yet - software uart on GPIO%d at %d baud (try `gps raw`)",
              GPS_RX, (int)gpsBaud);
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

// ---- buzzer ---------------------------------------------------------------
// buzzStart / buzzStop / buzzTick / buzzTone live up beside the button pollers.
static void cmdBuzz(const char *arg) {
  // buzz [ms] [freq] - both optional, e.g. "buzz 200 4000".
  int ms = 150, freq = BUZZ_FREQ;
  if (arg && *arg) {
    ms = atoi(arg);
    const char *sp = strchr(arg, ' ');
    if (sp && sp[1]) freq = atoi(sp + 1);
  }
  if (ms < 10)   ms = 10;
  if (ms > 2000) ms = 2000;
  LOGF("buzzer %d ms @ %d Hz", ms, freq);
  buzzTone((uint16_t)freq, (uint32_t)ms);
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
  else if (!strcmp(line, "inasweep")) cmdInaSweep();
  else if (!strcmp(line, "i2c"))     cmdI2c();
  else if (!strcmp(line, "enc"))     cmdEnc(arg);
  else if (!strcmp(line, "encmon"))  cmdEncMon();
  else if (!strcmp(line, "gps"))     cmdGps(arg);
  else if (!strcmp(line, "cpu"))     cmdCpu(arg);
  else if (!strcmp(line, "radio"))   cmdRadio();
  else if (!strcmp(line, "led1"))    cmdLed(0, arg);
  else if (!strcmp(line, "led2"))    cmdLed(1, arg);
  else if (!strcmp(line, "buzz"))    cmdBuzz(arg);
  else if (!strcmp(line, "ct62")) {
    // `ct62 mesh` walks the launcher and pulls the config - seconds of blocking
    // I/O - so it goes to the core-0 radio task like everything else.
    if      (!strcmp(arg, "mesh"))      mshPost(MSH_JOB_C3, "mesh");
    // `ct62 send <hexnode> <text>` - a direct TX test that needs no CYD at all.
    // Broadcast is 0xffffffff (Meshtastic's NODENUM_BROADCAST).
    else if (!strncmp(arg, "send ", 5)) {
      const char *a  = arg + 5;
      uint32_t    to = (uint32_t)strtoul(a, NULL, 16);
      const char *sp = strchr(a, ' ');
      if (!sp || !sp[1]) logLine("usage: ct62 send <hexnode|ffffffff> <text>");
      else               mshPostSend(to, sp + 1);
    }
    else                      cmdC3(arg);
  }
  // The radio work is POSTED to the core-0 Meshtastic task, never run here: the
  // loop must stay responsive to the encoder and console while the C3 link is busy.
  else if (!strcmp(line, "msh"))     mshPost(MSH_JOB_MESH, nullptr);
  else if (!strcmp(line, "mshpoll")) mshPost(MSH_JOB_POLL, nullptr);
  else if (!strcmp(line, "mshdbg"))  mshPostDbg(arg[0] ? (uint32_t)atoi(arg) : 5);
  else if (!strcmp(line, "mshbt"))   mshPost(MSH_JOB_BT, (arg[0] == 'o' && arg[1] == 'n') ? "on" : "off");
  else if (!strcmp(line, "msgsend")) {
    const char *c = strchr(arg, ',');
    if (!c) logLine("usage: msgsend:<hexnum>,<text>");
    else    mshPostSend((uint32_t)strtoul(arg, NULL, 16), c + 1);
  }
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
  static char   usb[128], lnk[128];
  static size_t usbLen = 0, lnkLen = 0;
  pumpOne(Serial,  usb, usbLen, false);        // J1 USB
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
  // Buzzer: LEDC square wave, silent (duty 0) until buzzTone() asks for a note.
  // A passive part, so pinMode+digitalWrite would only ever click it once.
  if (!ledcAttach(PIN_BUZZ, BUZZ_FREQ, 8)) logLine("[buzz] ledcAttach failed");
  ledcWrite(PIN_BUZZ, 0);

  // the CYD link and the CT62 app link are both hardware UARTs and always up.
  // The GPS is a bit-banged receiver on GPS_RX and takes no UART at all, so it
  // can never conflict with the CT62.
  // the IO board has no use for Bluetooth - never let the controller start.
  // (Nothing calls it, so this is belt-and-braces; `radio` reports the state.)
  btStop();
  Serial1.begin(INPUT_LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
  linkMux = xSemaphoreCreateMutex();      // Serial1 is written from two cores now
  mshTaskBegin();                         // the radio work lives on core 0 (msh_task.h)
  // 4 KB, not the 256-byte default: the C3 answers `want_config` with a BURST of
  // a few KB (my_info + node_info xN + config + moduleConfig + channel + metadata
  // + config_complete).  With the reader on a core that the GPS sampler shares,
  // a 256-byte FIFO overruns and the TAIL - which is config_complete - is lost,
  // leaving the CYD stuck on "opening the proto link ...".
  Serial2.setRxBufferSize(4096);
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
  // NO interrupt here.  The encoder is POLLED from loop() - see pollEncoder().
  // A CHANGE interrupt on a bouncing mechanical encoder was landing on core 0's
  // IDLE stack and tripping its canary ("MMU entry fault" / "Stack canary
  // watchpoint triggered (IDLE0)") whenever the radio was mid-transfer.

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
  pollEncoder();                               // polled quadrature decode (no ISR)
  flushEncoder();
  pollEncoderButton();
  pollSw2();
  buzzTick();                                  // end any button-tick beep
  pollCharger();
  pollBattery();
  pollGps();
  // Never touch the C3 UART while the core-0 Meshtastic task owns it.
  if (!mshBusy) c3Pump();
  pollConsole();
  pollDcir();
  pollVerbose();
  updatePulses();
  pollHeartbeat();
}



