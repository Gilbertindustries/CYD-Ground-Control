// ==========================================================================
// MavCydLink.h - the GPIO0/GPIO1 app link, on YOUR terms
// ==========================================================================
// Why not Meshtastic's SerialModule?
//   1. it is compiled out on ESP32-C3
//        src/modules/SerialModule.h:  ... && !defined(CONFIG_IDF_TARGET_ESP32C3)
//   2. its port is hard-wired to Serial2, which does not exist on a C3
//      (UART0 = console, UART1 = Serial1), which is almost certainly WHY the
//      chip is excluded in the first place
//   3. it takes its pins from the config protobuf, and the phone app's picker
//      cannot select 0 - which is this link's RX pin
// Re-enabling it therefore means editing their module AND their guard AND
// working around their UI.  This file does none of that.
//
// What it IS: UART1 on the CT62's GPIO0 (RX) / GPIO1 (TX) - exactly the S3's
// app link - speaking the same line protocol as src/rocketview/ct62-rx.  No
// Meshtastic internals, ~70 lines, and it stays out of their way.
//
// BONUS: Serial1.begin() on those pins RECLAIMS them from Meshtastic's I2C
// scan (pins_arduino.h declares SDA=1 / SCL=0), so the S3 can actually talk to
// us while Meshtastic is running, and the two chips stop fighting over the net.
//
// INSTALL - two edits in <meshtastic>/src/main.cpp:
//      #include "MavCydLink.h"        // with the other includes
//   in setup():   mavcyd::linkBegin();  // once
//   in loop():    mavcyd::linkPoll();   // every pass
//
// PROTOCOL (from the S3, newline terminated):
//   ping           -> pong
//   id             -> ct62 meshtastic <ver>
//   echo <text>    -> echo <text>
//   nodedb         -> the mesh node DB: `nodedb <n>`, one `node ...` line per
//                     node, then `nodedb end`    (read-only, for testing)
//   boot launcher  -> set the boot partition back to `factory` and restart
//
// `boot launcher` is the point: `ct62 mode launcher` on the S3 now works while
// MESHTASTIC is running, with no strap timing games and no reflash.
//
// `nodedb` is the read-only one: it walks the global `nodeDB` directly, so it
// needs nothing from Meshtastic's router or packet types.  `ct62 nodedb` on the
// S3 prints who this radio has heard.
//
// To also relay mesh TEXT messages over this link, see the note at the bottom.
// ==========================================================================
#pragma once

#include <Arduino.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <stdarg.h>

// mavcyd: `nodedb` walks Meshtastic's own node DB.  `nodeDB` is the global
// declared in NodeDB.h, and getValidTime() (RTC.h) gives the node ages; main.cpp
// already includes both, so this is belt-and-braces and lets this file stand
// alone.
#include "NodeDB.h"
#include "RTC.h"

namespace mavcyd {

#ifndef MAVCYD_LINK_RX
#define MAVCYD_LINK_RX 0
#endif
#ifndef MAVCYD_LINK_TX
#define MAVCYD_LINK_TX 1
#endif
#ifndef MAVCYD_LINK_BAUD
#define MAVCYD_LINK_BAUD 115200
#endif
#ifndef MAVCYD_LINK_VER
#define MAVCYD_LINK_VER "v0.1"
#endif

static char   _linkBuf[96];
static size_t _linkLen = 0;

static inline void _linkOut(const char *s)
{
    Serial1.println(s);
}

// printf straight onto the link.  The buffer is sized so a line can never
// overrun the S3's fixed receive buffer (it drops over-long lines whole).
static inline void _linkPrintf(const char *fmt, ...)
{
    char b[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    Serial1.println(b);
}

static inline void _linkReturnToLauncher()
{
    const esp_partition_t *factory =
        esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (!factory) {
        _linkOut("err no factory partition");
        return;
    }
    _linkOut("ct62:booting launcher");
    Serial1.flush();
    if (esp_ota_set_boot_partition(factory) == ESP_OK) {
        esp_restart();
    }
    _linkOut("err set_boot_partition failed");
}

// --------------------------------------------------------------------------
// `nodedb` - dump Meshtastic's node DB, one line per node, for testing.
// Read-only: it walks nodeDB directly (no router, no packet types), so it works
// whatever the mesh is doing.  Lines are kept short - the S3 reads them into a
// fixed 128-byte buffer:
//     nodedb <n>
//     node <num8> <short> <long> snr=<f> hop=<n> fav=<0|1> [mqtt] [self] age=<s|?>
//     nodedb end
// `age` is seconds since that node was last heard, and needs a synced clock
// (GPS or net); without one it prints `?`.
// --------------------------------------------------------------------------
static inline void _linkNodeDb()
{
    if (!nodeDB) {
        _linkOut("err no nodedb");
        return;
    }

    const size_t   n   = nodeDB->getNumMeshNodes();
    const uint32_t me  = nodeDB->getNodeNum();
    const uint32_t now = getValidTime(RTCQualityFromNet);

    _linkPrintf("nodedb %u", (unsigned)n);

    for (size_t i = 0; i < n; i++) {
        const meshtastic_NodeInfoLite *nd = nodeDB->getMeshNodeByIndex(i);
        if (!nd) {
            continue;
        }

        char age[12];
        if (now && nd->last_heard && now >= nd->last_heard) {
            snprintf(age, sizeof(age), "%us", (unsigned)(now - nd->last_heard));
        } else {
            snprintf(age, sizeof(age), "?");
        }

        _linkPrintf("node %08x %-5.5s %-24.24s snr=%.1f hop=%u fav=%d%s%s age=%s",
                    (unsigned)nd->num,
                    nd->has_user ? nd->user.short_name : "",
                    nd->has_user ? nd->user.long_name : "",
                    nd->snr,
                    nd->has_hops_away ? (unsigned)nd->hops_away : 0u,
                    nd->is_favorite ? 1 : 0,
                    nd->via_mqtt ? " mqtt" : "",
                    nd->num == me ? " self" : "",
                    age);
    }

    _linkOut("nodedb end");
}

static inline void _linkHandle(char *line)
{
    char *a = line;
    if (!strncmp(a, "boot ", 5)) {      // the S3 sends `boot launcher`
        a += 5;
    }
    while (*a == ' ') {
        a++;
    }
    if (!*a) {
        return;
    }

    if (!strcmp(a, "ping")) {
        _linkOut("pong");
    } else if (!strcmp(a, "id")) {
        Serial1.print("ct62 meshtastic ");
        Serial1.println(MAVCYD_LINK_VER);
    } else if (!strncmp(a, "echo ", 5)) {
        Serial1.print("echo ");
        Serial1.println(a + 5);
    } else if (!strcmp(a, "nodedb") || !strcmp(a, "nodes")) {
        _linkNodeDb();
    } else if (!strcmp(a, "launcher") || !strcmp(a, "factory")) {
        _linkReturnToLauncher();
    } else {
        Serial1.print("err unknown:");
        Serial1.println(a);
    }
}

// Call once, from setup().
static inline void linkBegin()
{
    _linkLen = 0;
    Serial1.begin(MAVCYD_LINK_BAUD, SERIAL_8N1, MAVCYD_LINK_RX, MAVCYD_LINK_TX);
}

// Call every pass of loop().  Cheap: five instructions when nothing arrives.
static inline void linkPoll()
{
    while (Serial1.available() > 0) {
        const char c = (char)Serial1.read();
        if (c == '\n' || c == '\r') {
            if (_linkLen) {
                _linkBuf[_linkLen] = 0;
                _linkLen = 0;
                _linkHandle(_linkBuf);
            }
        } else if (_linkLen < sizeof(_linkBuf) - 1) {
            _linkBuf[_linkLen++] = c;
        } else {
            _linkLen = 0;               // over-long line: drop it
        }
    }
}

// --------------------------------------------------------------------------
// Relaying actual MESH text over this link (optional, later)
// --------------------------------------------------------------------------
// The above gives you presence + the launcher hand-back.  To also push incoming
// mesh messages out of the link and inject outgoing ones into the mesh, this
// module has to talk to Meshtastic's router rather than just the UART:
//
//   * incoming: register a handler (as SerialModuleRadio does with
//     SinglePortModule) and print the payload in linkPoll()
//   * outgoing: build a meshtastic_MeshPacket and hand it to
//     service->sendToMesh(), exactly as SerialModule::sendPayload() does
//
// That is genuinely more work and it means touching Meshtastic's packet types,
// so it is deliberately left out of the version above.  For most GCS uses the
// WiFi/TCP client API (port 4403) is the better path for message traffic, and
// this link stays the low-level link/control channel.
// ==========================================================================

} // namespace mavcyd
