the ct62 launcher / selector.

it owns the "factory" partition and its only job is to pick which of the two
application slots boots:

    [SELECT APP] -> meshtastic OR rocketview

meshtastic lives in ota_0 and is the STOCK heltec ht62 binary - never rebuilt,
so it can be refreshed by dropping in a newer release .bin.
rocketview lives in ota_1 (built from src/rocketview/ct62-rx).
littlefs stays at meshtastic's stock offset and size so their prebuilt
filesystem image can be flashed unchanged.

    pio run -e esp32-c3-ct62-launcher -t upload

the launcher runs on every boot for which otadata points at factory - i.e. a
freshly flashed chip, or after an app hands back. it shows the menu on both
consoles (USB1 + DEBUG1) and on the app link, waits MENU_TIMEOUT_MS (8 s), then
boots the remembered slot (default rocketview). the choice is remembered in NVS.

********************************************************************************
THE RETURN PATH - read this before wiring it up
********************************************************************************
stock meshtastic CANNOT hand control back.  its image is an arduino-esp32 build
and it confirms itself at startup: the ht62 elf contains
esp_ota_get_state_partition and esp_ota_mark_app_valid_cancel_rollback, and it
does NOT define verifyRollbackLater.  that is exactly the "check PENDING_VERIFY,
mark the image valid" pattern - so meshtastic is permanently VALID in otadata
and the boot loader never rolls back to the launcher.

nothing outside the C3 can fix that either: the S3 can pull EN (reset) and BOOT
(GPIO9 -> ROM downloader), but the C3's ROM loader listens on UART0 and USB
only - never on the GPIO0/GPIO1 app link the S3 is wired to.  so the S3 cannot
erase otadata, force download mode into a usable port, or otherwise reach the
flash.

that leaves exactly three ways back from meshtastic to the selector:
  1. patch meshtastic (add a boot-time check that calls
     esp_ota_set_boot_partition(factory) - what official-mesh/dualboot does) and
     rebuild it, instead of using the stock .bin
  2. reflash over USB: `ct62 boot` on the S3, then
     pio run -e esp32-c3-ct62-launcher -t upload   (this only takes seconds,
     the launcher is small)
  3. add two jumper wires from the S3's DEBUG2 header (GPIO43/44) to the CT62's
     DEBUG1 header (GPIO20/21), after which the S3 can drive the ROM loader
     itself and flash either slot on command

rocketview, being our own code, comes back for free: it just calls
returnToSelector() below (which is esp_ota_set_boot_partition(factory) +
esp_restart()) and the menu is there again.
