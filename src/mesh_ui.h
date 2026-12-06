// ==========================================================================
// CYD GCS - Meshtastic tab  (node list, boot console, splash, messaging)
// ==========================================================================
// Everything the CYD shows for Meshtastic lives in mesh_ui.cpp.  The CYD never
// talks to the radio: the ESP32-S3 IO board runs the proto handshake and
// forwards short ASCII lines over the input link (see src/gcsio-fw).  main.cpp
// only dispatches to this module.
//
// Link lines this module consumes (S3 -> CYD):
//   msh:boot,<stage>   off|launcher|mesh|link|config|ready|fail
//   msh:info,<node>,<fw>,<cnt>            our node num, firmware, nodedb count
//   msh:node,<num>,<short>,<snr>,<hop>,<fav>,<long>,<bat>,<volt>
//   msh:end,<cnt>
//   log:<text>                            the S3's console, mirrored
//   msg:<num>,<text>                      an inbound text message
//   msgsent:<num>,<ok|err>                delivery result for an outbound one
// Lines this module sends (CYD -> S3):
//   msh                                   re-read the radio (refresh node DB)
//   msgsend:<num>,<text>                  send a text message
//   mshpoll                               read queued inbound messages
//   ct62 mon on | off , ct62 mesh          bootstrap the radio (see main.cpp)
// ==========================================================================
#pragma once

// screen entry: called from main.cpp's goScreen() (it already cleared the page)
void meshUiBeginList();
// Menu -> Meshtastic: always show the "Start Meshtastic?" prompt first
void meshUiEnterFromMenu();
void meshUiBeginLog();
void meshUiBeginLogo();
void meshUiBeginDetail();
void meshUiBeginThread();

// redraw (force = the page was just cleared, so drop the line caches)
void meshUiDrawList(bool force);
void meshUiDrawLog(bool force);
void meshUiDrawLogo();
void meshUiDrawDetail(bool force);
void meshUiDrawThread(bool force);

// input (main.cpp routes by screen)
void meshUiEncoder(int d);
void meshUiClick();
void meshUiBack();
bool meshUiTouch(int x, int y);     // true if the tap was consumed

// per-loop housekeeping (throttled log repaint, splash timer)
void meshUiTick();

// one link message, prefix stripped by main.cpp:
void meshUiOnMsh(const char *v);    // payload after "msh:"
void meshUiOnLog(const char *v);    // payload after "log:"
void meshUiOnMsg(const char *v);    // payload after "msg:"
void meshUiOnSent(const char *v);   // payload after "msgsent:"

// the keyboard's OK, when it was opened for a mesh message
void meshUiComposeDone(const char *text);

// a one-line description of the radio, for the Info page
const char *meshUiState();
// is Meshtastic actually up?  (the status bar's LoRa badge: green on, red off)
bool meshUiRadioOn();
