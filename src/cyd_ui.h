// ==========================================================================
// CYD GCS - shared UI contract (main.cpp  <->  the screen modules)
// ==========================================================================
// main.cpp used to own all of this.  It is lifted here so a screen module
// (src/mesh_ui.cpp) can draw with the SAME display, geometry, theme palette and
// screen enum without main.cpp having to hand anything over at runtime.
//
// Include order matters in main.cpp: this must come AFTER horizon.h/worldmap.h,
// because those expand their own fixed TFT_* styling before the theme-aware
// redefinitions below take effect (that ordering is what makes dark mode work
// without touching a single draw call site).
// ==========================================================================
#pragma once
#include <TFT_eSPI.h>

// ---------------- layout ----------------------------------------------------
#define SCREEN_W 320
#define SCREEN_H 240
#define HEADER_H 24                  // top status bar
#define ROW_H    22                  // list rows (wifi screen)

// ---------------- theme -----------------------------------------------------
// gDark lives in main.cpp (toggled in Settings, kept in NVS).  The palette is
// theme-aware in one place: every fillScreen/fillRect/setTextColor in every
// module follows the theme automatically.
extern bool gDark;
#define COL_LINE  (gDark ? 0x1082 : 0xD6FF)      // selected-row fill
#define COL_MUTED (gDark ? 0x8410 : 0x632C)      // secondary text
#define COL_SOFT  (gDark ? 0xC618 : 0x4228)      // tertiary text
#define COL_DIM   (gDark ? 0x3186 : 0x8410)      // disabled text
#define COL_ACC   (gDark ? 0xFBE0 : 0xC300)      // amber accent (dark orange in light)
#define COL_BAD   (gDark ? 0xF986 : 0xD800)      // red
#define COL_GOOD  (gDark ? 0x07E0 : 0x03E0)      // green (darker on white)

#undef TFT_BLACK
#define TFT_BLACK    (gDark ? 0x0000 : 0xFFFF)   // page background
#undef TFT_WHITE
#define TFT_WHITE    (gDark ? 0xFFFF : 0x0000)   // primary text / map coastline
#undef TFT_DARKGREY
#define TFT_DARKGREY (gDark ? 0x7BEF : 0xD69A)   // status-bar background
#undef TFT_SILVER
#define TFT_SILVER   (gDark ? 0xC618 : 0x8410)   // secondary text / outlines
#undef TFT_CYAN
#define TFT_CYAN     (gDark ? 0x07FF : 0x001F)   // map "own" pin (blue on white)

// ---------------- the one display (owned by main.cpp) -----------------------
extern TFT_eSPI tft;

// ---------------- screens ---------------------------------------------------
enum Screen { SCR_SPLASH, SCR_WIFI, SCR_KEYS, SCR_HUD, SCR_MENU, SCR_NET, SCR_PARAMS, SCR_CMDS, SCR_MAP,
              SCR_TLM, SCR_LEDS, SCR_NUM, SCR_PTUNE, SCR_PALL, SCR_KNOWN, SCR_SETTINGS, SCR_INFO,
              SCR_POWER, SCR_MESH, SCR_MESHLOG, SCR_MESHLOGO, SCR_MESHDETAIL, SCR_MESHTHREAD, SCR_MSC };

// ---------------- services main.cpp lends to the modules --------------------
void uiGoScreen(Screen s);                    // main.cpp's goScreen()
void uiDrawStatus(bool force);                // main.cpp's drawStatus()
void uiSendLink(const char *line);            // Serial1.println(line)
Screen uiCurrentScreen();                     // main.cpp's `scr`
// open the on-screen keyboard for a mesh message; OK calls meshUiComposeDone()
void uiComposeOpen(const char *title, const char *initial);
