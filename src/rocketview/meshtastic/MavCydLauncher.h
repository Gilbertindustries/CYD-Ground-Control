// ==========================================================================
// MavCydLauncher.h - the one patch a self-built Meshtastic image needs
// ==========================================================================
// Adds the single thing a STOCK Meshtastic cannot do: hand control back to the
// MavCyd launcher (the "factory" partition) so [SELECT APP] comes up again.
//
// Why stock cannot: Meshtastic is an arduino-esp32 build and it confirms its own
// image at startup - its ELF contains esp_ota_get_state_partition and
// esp_ota_mark_app_valid_cancel_rollback and does NOT define
// verifyRollbackLater.  So otadata marks the image VALID and the boot loader
// never rolls back to the launcher.  Nothing outside the C3 can fix that
// either: the ROM downloader listens on UART0 and USB only, never on the
// GPIO0/GPIO1 app link the S3 is wired to.  The app has to do it itself.
//
// THREE EDITS, all in the Meshtastic tree:
//
//   1. copy this file to        <meshtastic>/src/MavCydLauncher.h
//
//   2. in <meshtastic>/src/main.cpp, next to the other includes:
//
//          #include "MavCydLauncher.h"
//
//   3. in <meshtastic>/src/main.cpp, as the FIRST line of setup():
//
//          void setup()
//          {
//              mavcyd::checkReturnToLauncher();     // <-- add this
//              // ... meshtastic's own setup follows
//
// WHY A PIN, AND WHY AT STARTUP
//   The S3 already owns two of the C3's pins (GND14/U1):
//       GPIO38 -> EN      (reset, active low)
//       GPIO7  -> GPIO9   (the boot strap, and Meshtastic's BUTTON_PIN 9)
//   GPIO9 is the only spare signal between the two chips, but it cannot be the
//   trigger *during* a reset: held low when the ROM samples it, the chip enters
//   the ROM downloader instead of running this app.  So the S3 resets with
//   GPIO9 HIGH (normal boot) and pulls it low a moment later, and this check -
//   which runs before Meshtastic's button handling exists - sees the hold.
//   That ordering also keeps the strap from being read as a button press.
//
//   An UNPATCHED image simply ignores the hold and boots Meshtastic normally,
//   so this is safe to ship before you rebuild.
//
// S3 side:  `ct62 launcher`   (see cmdC3 in src/gcsio-fw/gcsio_main.cpp)
// ==========================================================================
#pragma once

#include <Arduino.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>

namespace mavcyd {

// How long GPIO9 must stay low (after which it is a deliberate request, not a
// glitch).  The S3 holds it for ~3.5 s, so this has ~1.5 s of margin.
#ifndef MAVCYD_HOLD_MS
#define MAVCYD_HOLD_MS 2000
#endif

// The CT62's GPIO9 (Meshtastic calls it BUTTON_PIN).  Wired to S3 GPIO7.
#ifndef MAVCYD_BOOT_PIN
#define MAVCYD_BOOT_PIN 9
#endif

// Call as the first statement of setup().  Returns immediately on a normal
// boot; never returns if the launcher hand-off was requested (it restarts).
static inline void checkReturnToLauncher()
{
    const esp_partition_t *factory =
        esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (!factory) {
        return;                     // built for a plain layout - nothing to hand back to
    }

    pinMode(MAVCYD_BOOT_PIN, INPUT_PULLUP);
    if (digitalRead(MAVCYD_BOOT_PIN) != LOW) {
        return;                     // normal boot: the S3 is holding it high
    }

    const uint32_t t0 = millis();
    while (digitalRead(MAVCYD_BOOT_PIN) == LOW && (uint32_t)(millis() - t0) < MAVCYD_HOLD_MS) {
        delay(5);
    }

    if ((uint32_t)(millis() - t0) < MAVCYD_HOLD_MS) {
        return;                     // released early - just a blip, carry on
    }

    if (esp_ota_set_boot_partition(factory) == ESP_OK) {
        esp_restart();
    }
}

} // namespace mavcyd
