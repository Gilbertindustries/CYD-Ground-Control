#!/usr/bin/env python3
"""Repaint-gating regression test for the HUD alert banner (src/main.cpp).

The bug this guards: the first implementation bumped uiGen every frame while an
alert was up ("everything is dirty, so nothing can punch through the banner").
That invalidated every cached region - status bar, data rows, cells, bottom
banner - at the 8 Hz HUD refresh rate, so the whole screen strobed while an
alert was displayed.

This models the current state machine (alertCollect + drawAlerts + the
"underneath repainted" handshake) and asserts the banner paints exactly ONCE
per content change, never per frame.
"""
HEADER_H = 24
ALERT_BY = HEADER_H + 6
SEV_ERROR, SEV_WARNING, SEV_INFO = 3, 4, 6


def alert_h(n):
    return 6 + n * 20


class Hud:
    """the alert-related slice of main.cpp's HUD state"""

    def __init__(self):
        self.ui_gen = 1
        self.trig_seq = 0
        self.trig_ms = 0
        self.hold_ms = 0
        self.paints = 0            # banner paints
        self.restores = 0          # uiGen bumps caused by the banner clearing
        self.a_gen = 0
        self.a_sig = 0
        self.was_up = False
        self.alerts = []           # [(text, sev, ms, seq)]
        self.seq = 0

    # ---- crsf.h: tlmPushAlert ------------------------------------------
    def push(self, text, sev, now):
        self.seq += 1                              # every arrival bumps the seq
        if self.alerts and self.alerts[-1][0] == text and now - self.alerts[-1][2] < 5000:
            t, s, _, _ = self.alerts[-1]
            self.alerts[-1] = (t, sev, now, self.seq)   # dedupe: refresh only
            return
        self.alerts.append((text, sev, now, self.seq))

    def worthy(self, sev):
        return sev <= SEV_WARNING

    def visible(self, now):
        return self.hold_ms and (now - self.trig_ms) < self.hold_ms

    # ---- main.cpp: alertCollect ----------------------------------------
    def collect(self, now):
        if not self.alerts:
            return []
        t, s, ms, seq = self.alerts[-1]
        if seq != self.trig_seq:                   # new arrival arms the hold
            self.trig_seq = seq
            self.trig_ms = now
            self.hold_ms = 0 if not self.worthy(s) else (12000 if s <= SEV_ERROR else 7000)
        if not self.visible(now):
            return []
        out = []
        for txt, sev, ams, _ in reversed(self.alerts):
            if len(out) >= 3:
                break
            if not self.worthy(sev) or now - ams > 60000:
                continue
            out.append((txt, sev))
        return out

    # ---- main.cpp: drawAlerts ------------------------------------------
    def draw(self, lines, covered):
        if not lines:
            self.a_sig = 0
            return
        sig = 2166136261
        for txt, sev in lines:
            for ch in txt.encode():
                sig = ((sig ^ ch) * 16777619) & 0xFFFFFFFF
            sig = ((sig ^ sev) * 16777619) & 0xFFFFFFFF
        if self.a_gen == self.ui_gen and self.a_sig == sig and not covered:
            return
        self.a_gen = self.ui_gen
        self.a_sig = sig
        self.paints += 1

    # ---- main.cpp: drawHud (the parts that matter) ---------------------
    def frame(self, now, replaced_under=False):
        """replaced_under: a HUD value under the banner changed this frame"""
        lines = self.collect(now)
        up = len(lines) > 0
        if self.was_up and not up:
            self.ui_gen += 1
            self.restores += 1
        self.was_up = up
        self.draw(lines, up and replaced_under)


def main():
    fails = 0

    def chk(name, cond, detail=""):
        nonlocal fails
        print(("PASS " if cond else "FAIL ") + name + ("  " + detail if detail else ""))
        fails += 0 if cond else 1

    # 1. static screens with no alerts stay quiet
    h = Hud()
    for t in range(0, 5000, 120):
        h.frame(t)
    chk("no alert -> no banner paint", h.paints == 0, "paints=%d" % h.paints)

    # 2. one ERROR alert, static telemetry, FC repeats it every second for 12 s
    h = Hud()
    h.push("EKF3 IMU0 yaw reset", SEV_ERROR, 1000)
    for t in range(1000, 13000, 120):
        if t % 1000 == 0:
            h.push("EKF3 IMU0 yaw reset", SEV_ERROR, t)   # 1 Hz repetition
        h.frame(t)
    chk("alert paints exactly once while it stays on screen", h.paints == 1,
        "paints=%d over %d frames" % (h.paints, (13000 - 1000) // 120))

    # 3. a value changing underneath repaints the banner only on those frames
    h = Hud()
    h.push("Failsafe: RC lost", SEV_ERROR, 1000)
    h.frame(1000)                       # appears
    frames = list(range(1120, 5000, 120))
    changed = set(frames[::3])          # every 3rd frame a HUD value changes
    for t in frames:
        h.frame(t, replaced_under=(t in changed))
    expect = 1 + len(changed)
    chk("banner repaints only when something under it repainted",
        h.paints == expect, "paints=%d expected=%d" % (h.paints, expect))

    # 4. expiry -> exactly one restore repaint, then silence
    h = Hud()
    h.push("Battery failsafe", SEV_ERROR, 1000)
    for t in range(1000, 41000, 120):
        h.frame(t)
    chk("clearing the banner re-dirties the screen once", h.restores == 1,
        "restores=%d" % h.restores)
    chk("no paints after the hold expires", h.paints == 1, "paints=%d" % h.paints)

    # 4b. two messages in the SAME millisecond must still re-arm
    h = Hud()
    h.push("EKF variance", SEV_WARNING, 5000)
    h.push("EKF lane switch", SEV_ERROR, 5000)
    h.frame(5000)
    chk("same-millisecond arrivals re-arm the hold", h.paints == 1
        and h.hold_ms == 12000, "paints=%d hold=%d" % (h.paints, h.hold_ms))

    # 5. INFO/NOTICE must never pop up
    h = Hud()
    h.push("Throttle armed", SEV_INFO, 1000)
    for t in range(1000, 6000, 120):
        h.frame(t)
    chk("INFO messages never paint", h.paints == 0, "paints=%d" % h.paints)

    # 6. a second, different message re-paints once (content changed)
    h = Hud()
    h.push("PreArm: Throttle high", SEV_WARNING, 1000)
    h.frame(1000)
    h.push("EKF variance", SEV_WARNING, 2200)
    for t in range(1120, 4000, 120):
        h.frame(t)
    chk("new message repaints once", h.paints == 2, "paints=%d" % h.paints)

    print()
    print("ALL PASS - banner repaints only on change, never per frame"
          if fails == 0 else "%d FAILURE(S)" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())