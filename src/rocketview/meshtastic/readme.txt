building your own Meshtastic for the HT-CT62
============================================
You do NOT need this to run stock Meshtastic - the launcher boots the stock
release binary from ota_0 with no changes at all.  You only need your own build
to get things the stock image cannot do:

  * HAND THE LAUNCHER BACK (the return path).  See MavCydLauncher.h in this
    folder - three small edits, and `ct62 launcher` on the S3 becomes a
    working "back to [SELECT APP]" instead of a reflash.
  * the Serial module, if you want the GCS to talk over the GPIO0/GPIO1 app
    link.  Meshtastic compiles it out on ESP32-C3:
        src/modules/SerialModule.h:
          #if ((defined(ARCH_ESP32) || ...) &&
               !defined(CONFIG_IDF_TARGET_ESP32S2) && !defined(CONFIG_IDF_TARGET_ESP32C3))
    so you must delete the `!defined(CONFIG_IDF_TARGET_ESP32C3)` term to re-enable
    it.  Be aware of two things before you do: the module's pin number 0 cannot
    be set from the phone app (its picker starts at 1, and this link's RX is
    GPIO0), and Meshtastic's I2C scan claims GPIO0/GPIO1 at boot
    (pins_arduino.h: SDA=1, SCL=0).  The app link through Meshtastic is the
    fiddly path - WiFi/TCP (client API on port 4403) is the clean one.
  * matching partition labels/offsets - see below.

HOW TO BUILD
------------
    git clone --recursive https://github.com/meshtastic/firmware
    cd firmware
    pio run -e heltec-ht62-esp32c3-sx1262

  --recursive matters (their protobuf submodules).  The platform is pinned in
  variants/esp32/esp32-common.ini to a pioarduino build of platform-espressif32
  and PlatformIO will fetch it.  Expect a long first build (many minutes); it is
  the Arduino 3.x core plus NimBLE plus RadioLib.

  The result to flash is the app-only image:
      .pio/build/heltec-ht62-esp32c3-sx1262/firmware.bin
  -> launcher layout:  ota_0 / label "app"  at 0x070000
        esptool --port <COM> write-flash 0x070000 .pio/build/heltec-ht62-esp32c3-sx1262/firmware.bin

  A release .bin of the same name is ~2,116,848 B; your build will be close to
  that.  ota_0's slot is 0x220000 (2,228,224 B), so keep an eye on the size.

MATCHING OUR PARTITION TABLE (optional but tidy)
------------------------------------------------
  src/rocketview/ct62-launcher/partitions.csv already uses Meshtastic's own
  labels (app / flashApp / spiffs) and keeps spiffs at its stock offset and
  size, so a Meshtastic build is happy with it as-is.  If you want the build
  itself to be checked against our layout, point the env at our table:

      board_build.partitions = <path>/src/rocketview/ct62-launcher/partitions.csv

  Do NOT set that on the RocketView env without also setting
  board_upload.offset_address, or PlatformIO would flash RocketView into
  `factory` and overwrite the launcher.

GOTCHAS
-------
  * Meshtastic's BLE-OTA feature writes to the OTHER ota slot - ota_1, the
    `flashApp` partition, which is where RocketView lives.  A Meshtastic OTA
    update would overwrite RocketView.  Treat the OTA slot as Meshtastic's, or
    don't use BLE-OTA on this board.
  * Keep the stock release .bin around; it is a known-good fallback that needs
    no patch and no build.
  * `ct62 launcher` only works on an image built with MavCydLauncher.h.  On a
    stock image it is harmless - the strap hold is simply ignored.
  * The S3 blocks for ~3.5 s while it performs the reset-plus-hold sequence,
    which stalls the CYD link briefly.  That is deliberate: the hold has to be
    continuous for the app's check to see it.

TWO PATCHES, TWO DIFFERENT PROBLEMS
-----------------------------------
  MavCydLauncher.h   strap trigger.  Works when Meshtastic controls the pins
                     (it does not answer on the app link), so the S3 resets the
                     C3 and holds GPIO9 low.  Triggered by `ct62 launcher`.

  MavCydLink.h       the app link itself.  UART1 on GPIO0/GPIO1, our protocol,
                     and a `boot launcher` command.  Triggered by
                     `ct62 mode launcher` - i.e. the ordinary filter-free link
                     path.  Also reclaims GPIO0/GPIO1 from Meshtastic's I2C scan.

  You can install either or both.  MavCydLink.h is the better one to have: no
  strap timing, and the S3 stops fighting Meshtastic over the pins.  Keep
  MavCydLauncher.h as the fallback for an image that cannot open the link.

  MavCydLink.h also answers `nodedb`: `ct62 nodedb` on the S3 prints the mesh
  node DB, one line per node (number, names, SNR, hops, favourite, age).  It is
  a read-only walk of the global `nodeDB`, so it needs no packet types and no
  router access - just the rebuild that includes MavCydLink.h.  A stock image
  ignores it.

VERIFY THE ASSUMPTIONS ON YOUR CLONE FIRST
------------------------------------------
  These three decide whether any of the above is needed, and take seconds:

      grep -rn "PIN_SERIAL_RX\|PIN_SERIAL_TX" .        # expect nothing useful
      grep -n  "Serial2" src/modules/SerialModule.cpp  # expect real hits
      grep -rn "HAS_SERIAL_MODULE" src/                # expect the C3 guard

  If the first is empty, then defining PIN_SERIAL_RX / PIN_SERIAL_TX in
  variant.h does nothing at all - the pins come from the config protobuf, and
  the port is Serial2, which a C3 does not have.  That is why this folder ships
  its own link instead of trying to re-enable theirs.

