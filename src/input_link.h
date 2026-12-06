 // ==========================================================================
// CYD GCS - input link protocol (shared by the CYD and Pico firmwares)
//
// UART 115200 8N1, newline-terminated ASCII lines.
//
// Active dialect - MicroPython on the Pico:
//   rp_ok           Pico booted
//   rt:<n>          absolute encoder position (resets on click / max / min)
//   rt_max          encoder ran past +20 (CYD steps once, Pico resets to 0)
//   rt_min          encoder ran past -20
//   rt_click        button short press  -> select / toggle popup
//   rt_long_click   button held 600 ms  -> back; rescan if no popup
//   hb              optional heartbeat (see README) for live link status
//   bat:<volts>     GCS battery voltage, every 5 s
//   bat:charging_started / bat:charge_stopped   charger state (boot + change)
//   gps:<lat>,<lon>,<sats>,<hdop>   GCS GPS fix,1 Hz (UART1 9600 on GP8/GP9,
//                                   NMEA GGA validated with checksum)
//   gps:nofix       GPS module has no fix
//
// Bundles: since the GPS revision the Pico may pack several messages into one
// newline-terminated line separated by '|', flushed every ~20 ms, e.g.
//   "rt:3|rt_click|gps:51.5074,-0.1278,9,0.9"
// The CYD splits on '|' before dispatching, so lines can be much longer than a
// single message (CYD rxLine is 256 bytes; over-long lines are dropped whole).
//
// Legacy dialect (Arduino src/pico_main.cpp, still parsed by the CYD):
//   E:<n>  S  B:<1..3>  HB  PICO:BOOT
//
// CYD to Pico:
//   CYD:HI               informational greeting
//   led1:on | led1:off   LED 1 (red)   - pico_fw.py handle_cmd()
//   led2:on | led2:off   LED 2 (green)
//   (ledN:pulse[:n] is also understood by the Pico)
//
// GCSio (ESP32-S3) additions - it replaces the Pico and also fronts the CT62's
// Meshtastic radio, so it adds two families of line:
//   alert:<sev>,<text>   the IO board (or its radio) has a fault -> the CYD pops
//                        it up in the HUD alert banner. <sev> is a MAV_SEVERITY
//                        (0 = emergency ... 4 = warning); lower = redder/longer.
//                        Up to THREE lines are sent per event (the banner stacks
//                        the newest on top) and it shows on ANY screen, not just
//                        the HUD. Sent on the boot AFTER a crash (the exception
//                        text survives in RTC, the chip does not) and on demand.
//   msh:boot,<stage>     the Meshtastic tab: off|launcher|mesh|link|config|
//   msh:info,<node>,<fw>,<cnt>          ready|fail, our node/firmware/nodedb
//   msh:node,<num>,<short>,<snr>,<hop>,<fav>,<long>,<bat>,<volt>   one per node
//   msh:end,<cnt>                       end of the node list
// CYD -> GCSio:
//   msh                  re-read the radio (the Meshtastic tab's "refresh")
// ==========================================================================
#pragma once

#define INPUT_LINK_BAUD 115200

// CYD side wiring (free header GPIOs on the 2432S028R)
#define CYD_LINK_RX 22   // CYD input  <- Pico GP0 (TX)
#define CYD_LINK_TX 27   // CYD output -> Pico GP1 (RX)

// Link considered lost after this long without any byte from the Pico
#define INPUT_LINK_TIMEOUT_MS 3000