// ==========================================================================
// GCSio - Meshtastic radio task (runs on its OWN CORE)
// ==========================================================================
// c3Proto() / c3PollMsgs() / the `ct62 mesh` boot walk block for SECONDS and
// spin on the C3 UART.  Running that from the Arduino loopTask put every
// encoder detent, console byte and status tick behind it - and, worse, an
// encoder interrupt could land on core 0's IDLE stack while the link was
// mid-transfer ("Stack canary watchpoint triggered (IDLE0)" / "MMU entry fault").
//
// So the radio work gets its own task on core 0 (the S3's radios are off, so
// core 0 is otherwise idle).  The loop only POSTS a job and moves on; while the
// task is busy the loop does not touch the C3 UART at all (see mshBusy).
//
// Included by gcsio_main.cpp AFTER the proto/messaging helpers it calls.
// ==========================================================================
#pragma once
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

enum MshJob : uint8_t {
  MSH_JOB_NONE = 0,
  MSH_JOB_MESH,      // c3MeshRequest()          - release the C3 + config handshake
  MSH_JOB_C3,        // cmdC3(<mshJobText>)      - the long `ct62 mesh` boot walk
  MSH_JOB_POLL,      // cmdMsgPoll()             - read queued messages
  MSH_JOB_SEND,      // cmdMsgSend()             - send a text
  MSH_JOB_BT,        // cmdMshBt()               - Meshtastic Bluetooth on/off
  MSH_JOB_DBG,       // cmdMshDbg()              - dump every frame
};

static volatile MshJob mshJob     = MSH_JOB_NONE;
static volatile bool   mshBusy    = false;      // the task owns the C3 UART / link
static char            mshJobText[128] = "";
static uint32_t        mshJobArg  = 0;

// post a job (called from the loop; the task picks it up within ~15 ms)
static void mshPost(MshJob j, const char *text) {
  if (text) { strncpy(mshJobText, text, sizeof(mshJobText) - 1); mshJobText[sizeof(mshJobText) - 1] = 0; }
  else      mshJobText[0] = 0;
  __sync_synchronize();                         // publish the text before the job
  mshJob = j;
}
static void mshPostSend(uint32_t to, const char *text) {
  strncpy(mshJobText, text, sizeof(mshJobText) - 1);
  mshJobText[sizeof(mshJobText) - 1] = 0;
  mshJobArg = to;
  __sync_synchronize();
  mshJob = MSH_JOB_SEND;
}
static void mshPostDbg(uint32_t secs) { mshJobArg = secs; mshJob = MSH_JOB_DBG; }

static void mshTask(void *) {
  uint32_t lastHb = 0;
  for (;;) {
    MshJob j = mshJob;
    if (j != MSH_JOB_NONE) {
      mshJob = MSH_JOB_NONE;
      mshBusy = true;                           // the loop must keep off the C3 UART
      char b[160];
      switch (j) {
        case MSH_JOB_MESH: c3MeshRequest(); break;
        case MSH_JOB_C3:   cmdC3(mshJobText); break;
        case MSH_JOB_POLL: cmdMsgPoll(); break;
        case MSH_JOB_SEND: snprintf(b, sizeof(b), "%08x,%s", (unsigned)mshJobArg, mshJobText);
                           cmdMsgSend(b); break;
        case MSH_JOB_BT:   cmdMshBt(mshJobText); break;
        case MSH_JOB_DBG:  snprintf(b, sizeof(b), "%u", (unsigned)mshJobArg);
                           cmdMshDbg(b); break;
        default: break;
      }
      mshBusy = false;
    }

    // CONTINUOUS CLIENT.  While a session is live, keep draining the stream: this
    // is what makes inbound messages arrive on their own (`msg:` rides the packet
    // push) and the node list update without anyone pressing refresh.  A
    // heartbeat every ~15 s stops the device dropping our client slot.
    if (mshReady) {
      mshBusy = true;
      mshPump(25);
      if ((uint32_t)(millis() - lastHb) > 15000) { c3Heartbeat(); lastHb = millis(); }
      mshBusy = false;
    }

    vTaskDelay(pdMS_TO_TICKS(15));
  }
}

// 6144 rather than 4096: c3DecodePacket() and friends keep a few hundred bytes
// of payload buffers on this stack.
// PRIORITY 3 - ABOVE the softgps sampler (2).  Both live on core 0, and the GPS
// sampler busy-waits ~1 ms inside every byte (~600 ms of every second at 1 Hz
// NMEA).  If the GPS outranked the radio the transfers would miss their
// timeouts and the CYD would sit on "opening the proto link ..." forever.
static void mshTaskBegin() {
  xTaskCreatePinnedToCore(mshTask, "meshtastic", 6144, nullptr, 3, nullptr, 0);
}
