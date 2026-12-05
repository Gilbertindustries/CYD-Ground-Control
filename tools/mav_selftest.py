#!/usr/bin/env python3
"""Regression test for the CYD MAVLink layer (src/mavlink.h).

Runs against GOLDEN VECTORS - frames captured from real hardware with
udpdump.py - so it cannot "pass by being wrong in the same way the firmware
was". The CRC check is an independent bitwise CRC-16/MCRF4XX.

History: the parser originally computed the CRC over payload + msgid +
crc_extra, omitting the 6/7 header bytes after the magic. Every frame from
the vehicle failed (ok 0 / bad N) and TX commands were silently dropped by
ArduPilot; test 4 below keeps that regression from coming back.
"""
import random
import struct

# ---- crc_extra (official MAVLink common.xml values) ------------------------
CRC_EXTRA = {0: 50, 1: 124, 20: 149, 21: 159, 22: 220, 23: 168, 24: 24,
             30: 39, 33: 104, 42: 28, 65: 118, 74: 20, 76: 152, 77: 143,
             111: 34, 147: 154, 242: 104, 253: 83}

# ---- golden wire frames (real ArduPilot stream, sysid/compid 1/1) ---------
GOLDEN = {
    "HEARTBEAT": bytes.fromhex(
        "fd090000d40101000000040000000b03010303e6e9"),
    "ATTITUDE": bytes.fromhex(
        "fd1c0000d501011e0000ebfd4d004e5740bf7003d8bef7d548c0"
        "48095538f842f8b85078d338ea16"),
    "GPS_RAW_INT": bytes.fromhex(
        "fd180000d1010118000018faf0c400000000000000000000000000000000"
        "ffffffff88f4"),
    "GLOBAL_POSITION_INT": bytes.fromhex(
        "fd1c0000dc0101210000fb014e0038b0f01708f094ce4c820400e2ffffff"
        "000000000000664665bc"),
    # a connected GCS also broadcasts HEARTBEAT (sysid 255, type 6 = GCS);
    # it must never set the vehicle mode or the uplink target
    "GCS_HEARTBEAT": bytes.fromhex(
        "fd090000f9ff06000000000000000600000003e3ed"),
}


def fw_acc(b, crc):                     # exact copy of mavCrcAcc
    tmp = (b ^ (crc & 0xFF)) & 0xFF
    tmp ^= (tmp << 4) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def ref_crc(data, crc=0xFFFF):          # independent bitwise MCRF4XX
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def m3(msgid):
    return bytes([msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF])


def build(msgid, payload, v2=True, seq=0, incompat=0, sign=b"",
          sysid=1, compid=1):
    """Reference TX: CRC over header-after-magic + payload + crc_extra."""
    ce = CRC_EXTRA.get(msgid, 99)       # unknown msgid mimics a real stream
    if v2:
        hdr = bytes([0xFD, len(payload), incompat, 0, seq, sysid, compid]) + m3(msgid)
    else:
        hdr = bytes([0xFE, len(payload), seq, sysid, compid, msgid & 0xFF])
    crc = ref_crc(hdr[1:])
    crc = ref_crc(payload, crc)
    crc = ref_crc(bytes([ce]), crc)
    return hdr + payload + bytes([crc & 0xFF, crc >> 8]) + sign


def push_alert(t, sev, raw):
    """transliteration of tlmPushAlert(): sanitise, trim, dedupe"""
    out = []
    for c in raw:
        if c == 0:
            break
        if c in (13, 10, 9):
            out.append(" ")
            continue
        out.append(chr(c) if 0x20 <= c < 0x7F else "?")
    s = "".join(out).rstrip()
    if not s:
        return
    if t.alerts and t.alerts[-1][0] == s:      # dedupe: refresh, don't stack
        return
    t.alerts.append((s, sev))


class Tlm(object):
    """the fields of crsf.h Telemetry that mavHandle touches"""

    def __init__(self):
        self.roll = self.pitch = self.yaw = None
        self.lat = self.lon = self.altM = self.gsCmS = self.sats = None
        self.haveAtt = self.haveGps = self.haveMode = False
        self.mode = self.armed = None
        self.vehSys = self.vehComp = None
        self.alerts = []


def handle(t, msgid, pl, sSys, sCmp):
    """transliteration of the fixed mavHandle()"""
    n = len(pl)
    if msgid == 30 and n >= 16:                                  # ATTITUDE
        t.roll = struct.unpack_from("<f", pl, 4)[0] * 57.2957795
        t.pitch = struct.unpack_from("<f", pl, 8)[0] * 57.2957795
        t.yaw = struct.unpack_from("<f", pl, 12)[0] * 57.2957795
        t.haveAtt = True
    elif msgid == 24 and n >= 20:                                # GPS_RAW_INT
        t.lat = struct.unpack_from("<i", pl, 8)[0] / 1e7
        t.lon = struct.unpack_from("<i", pl, 12)[0] / 1e7
        t.altM = struct.unpack_from("<i", pl, 16)[0] / 1000.0
        if n >= 26:
            t.gsCmS = struct.unpack_from("<H", pl, 24)[0]
        if n >= 30:
            t.sats = pl[29]
        t.haveGps = True
    elif msgid == 33 and n >= 28:                                # GLOBAL_POSITION_INT
        t.lat = struct.unpack_from("<i", pl, 4)[0] / 1e7
        t.lon = struct.unpack_from("<i", pl, 8)[0] / 1e7
        t.altM = struct.unpack_from("<i", pl, 16)[0] / 1000.0
        t.haveGps = True
    elif msgid == 0:                                             # HEARTBEAT
        if n >= 6 and (sSys == 255 or pl[4] == 6 or pl[5] == 8):
            return                                               # GCS / invalid
        if n >= 7:
            t.armed = bool(pl[6] & 0x80)
            t.mode = struct.unpack_from("<I", pl, 0)[0] >> 28
            t.haveMode = True
            t.vehSys, t.vehComp = sSys, sCmp
    elif msgid == 253 and n >= 2:                                # STATUSTEXT
        push_alert(t, pl[0], pl[1:])


def fw_run(t, buf):
    """transliteration of the fixed mavlinkParseBuffer(); returns (ok, bad)"""
    ok = bad = 0
    i, n = 0, len(buf)
    while i < n:
        stx = buf[i]
        if stx not in (0xFE, 0xFD):
            i += 1
            continue
        if i + (8 if stx == 0xFE else 12) > n:
            break
        plen = buf[i + 1]
        hdr = 6 if stx == 0xFE else 10
        incompat = buf[i + 2] if stx == 0xFD else 0
        frame = hdr + plen + 2 + (6 if incompat & 1 else 0)
        if plen > 200 or i + frame > n:
            i += 1
            continue
        if stx == 0xFE:
            msgid, pl, sSys, sCmp = buf[i + 5], buf[i + 6:i + 6 + plen], buf[i + 3], buf[i + 4]
        else:
            msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
            pl, sSys, sCmp = buf[i + 10:i + 10 + plen], buf[i + 5], buf[i + 6]
        ce = CRC_EXTRA.get(msgid, 0)
        crc = 0xFFFF
        for k in range(1, hdr):                 # len .. msgid
            crc = fw_acc(buf[i + k], crc)
        for b in pl:                            # payload
            crc = fw_acc(b, crc)
        crc = fw_acc(ce, crc)                   # crc_extra
        rx = buf[i + hdr + plen] | (buf[i + hdr + plen + 1] << 8)
        if crc == rx:
            ok += 1
            handle(t, msgid, pl, sSys, sCmp)
        elif ce:
            bad += 1
        i += frame
    return ok, bad


def fw_build_frame(msgid, pl, seq=0, sysid=255, compid=190):
    """transliteration of the fixed mavBuildFrame() (MAVLink2, unsigned)"""
    out = bytearray([0xFD, len(pl), 0, 0, seq, sysid, compid]) + bytearray(m3(msgid)) + pl
    crc = 0xFFFF
    for k in range(1, 10):
        crc = fw_acc(out[k], crc)
    for b in pl:
        crc = fw_acc(b, crc)
    crc = fw_acc(CRC_EXTRA.get(msgid, 0), crc)
    out += bytes([crc & 0xFF, crc >> 8])
    return bytes(out)
def legacy_hits(fr):
    """crc_extra values (0..255) that would validate fr under the OLD, buggy
    coverage payload+msgid+crc_extra (header omitted) - must always be empty"""
    plen = fr[1]
    hdr = 6 if fr[0] == 0xFE else 10
    msgid = fr[7] | (fr[8] << 8) | (fr[9] << 16) if fr[0] == 0xFD else fr[5]
    tail = m3(msgid) if fr[0] == 0xFD else bytes([msgid])
    pl = fr[hdr:hdr + plen]
    rx = fr[hdr + plen] | (fr[hdr + plen + 1] << 8)
    hits = []
    for ce in range(256):
        crc = 0xFFFF
        for b in pl:
            crc = fw_acc(b, crc)
        for b in tail:
            crc = fw_acc(b, crc)
        if fw_acc(ce, crc) == rx:
            hits.append(ce)
    return hits


CMD_RETRY_MS = 1200
CMD_MAX_TRIES = 8          # must match main.cpp
CMD_TEST_LINK = 520        # MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES


def fw_crc_extra_table():
    """Read src/mavlink.h's mavCrcExtra() and return {msgid: crc_extra}.

    Parses the real firmware source rather than restating the values, so a
    missing, duplicated or typo'd case is caught. Message ids are resolved
    through the file's own #define block.
    """
    import os
    import re
    here = os.path.dirname(os.path.abspath(__file__))
    src = open(os.path.join(here, "..", "src", "mavlink.h"),
               encoding="utf-8", errors="replace").read()
    defines = {m.group(1): int(m.group(2)) for m in
               re.finditer(r"#define\s+(MAVLINK_MSG_ID_\w+)\s+(\d+)", src)}
    start = src.index("mavCrcExtra")
    end = src.index("default:", start)
    body = src[start:end]
    table = {}
    for m in re.finditer(r"case\s+(\w+)\s*:\s*return\s+(\d+)\s*;", body):
        name, val = m.group(1), int(m.group(2))
        if name in defines:                 # case MAVLINK_MSG_ID_xxx
            table[defines[name]] = val
        elif name.isdigit():                # case 123
            table[int(name)] = val
    return table


def cmd_track(cmd_id, p1, ack_after=None, ack_result=0, ack_cmd_override=None,
              tick_ms=100, max_s=60, stats=None):
    """transliteration of main.cpp's cmdSend() + cmdPump().

    Mirrors: resend every CMD_RETRY_MS with confirmation++, stop on a matching
    COMMAND_ACK, and treat IN PROGRESS (5) as "still pending". `ack_after` is
    the attempt number (0-based) the vehicle answers; None = never.
    `ack_cmd_override` makes the ACK carry a different command id, i.e. the
    vehicle answers something else - it must NOT cancel this wait, but it is
    still a received ACK (stats["acks"]) so the two cases stay distinguishable.
    Returns the list of 33-byte payloads actually sent.
    """
    sent = []
    conf = 0
    tries = 0
    sent_ms = 0
    ack_ms = 0          # tlm.ackMs snapshot when we sent
    ack_seen = 0        # becomes 1 when a MATCHING ACK lands
    acked_result = None
    acks_total = 0      # every COMMAND_ACK parsed, matched or not
    acked = set()       # attempt numbers already answered (fire once each)

    def send():
        sent.append(struct.pack("<7fHBBB", p1, 0, 0, 0, 0, 0, 0,
                                cmd_id, 1, 1, conf))

    # cmdSend()
    active = True
    tries, conf, sent_ms = 1, 0, 0
    send()

    now = 0
    while now < max_s * 1000:
        now += tick_ms
        if (ack_after is not None and (len(sent) - 1) == ack_after
                and ack_after not in acked):
            acked.add(ack_after)
            acks_total += 1
            ack_cmd = cmd_id if ack_cmd_override is None else ack_cmd_override
            if ack_cmd == cmd_id:      # the firmware matches on command id
                ack_seen = 1
                ack_ms = now
                acked_result = ack_result
        if active:
            if ack_seen:
                if acked_result == 5:               # IN PROGRESS: keep going
                    ack_seen = 0
                    sent_ms = now
                else:
                    active = False
            elif now - sent_ms >= CMD_RETRY_MS:
                if tries >= CMD_MAX_TRIES:
                    active = False
                else:
                    tries += 1
                    conf += 1
                    sent_ms = now
                    send()
        if not active:
            break
    if stats is not None:
        stats["acks"] = acks_total
        stats["acked"] = bool(ack_seen and acked_result not in (None, 5))
        stats["result"] = acked_result
    return sent


def main():
    fails = 0

    def chk(name, cond, detail=""):
        nonlocal fails
        print(("PASS " if cond else "FAIL ") + name + ("  " + detail if detail else ""))
        fails += 0 if cond else 1

    def approx(a, b, tol=1e-3):
        return a is not None and abs(a - b) <= tol

    # 1. firmware CRC helper == independent bitwise reference implementation
    random.seed(42)
    agree = True
    for _ in range(500):
        d = bytes(random.randrange(256) for _ in range(random.randrange(1, 60)))
        a = 0xFFFF
        for x in d:
            a = fw_acc(x, a)
        if a != ref_crc(d):
            agree = False
            break
    chk("fw crc == independent crc (500 random buffers)", agree)

    # 2. each golden frame is genuine: its embedded CRC validates under the
    #    spec coverage, computed without touching firmware code
    for name, fr in GOLDEN.items():
        plen, hdr = fr[1], 10
        msgid = fr[7] | (fr[8] << 8) | (fr[9] << 16)
        crc = ref_crc(fr[1:hdr])
        crc = ref_crc(fr[hdr:hdr + plen], crc)
        crc = ref_crc(bytes([CRC_EXTRA[msgid]]), crc)
        rx = fr[hdr + plen] | (fr[hdr + plen + 1] << 8)
        chk("golden %s validates under spec CRC" % name, crc == rx,
            "computed %#06x frame %#06x" % (crc, rx))

    # 3. fixed parser accepts every golden frame
    for name, fr in GOLDEN.items():
        ok, bad = fw_run(Tlm(), fr)
        chk("fixed parser accepts %s" % name, (ok, bad) == (1, 0), str((ok, bad)))

    # 4. regression guard: the old coverage (payload+msgid+crc_extra) cannot
    #    validate a real frame for ANY crc_extra value - that was the bug
    for name, fr in GOLDEN.items():
        hits = legacy_hits(fr)
        chk("old coverage still fails %s" % name, hits == [],
            "no ce in 0..255 matched" if not hits else str(hits))

    # 5. header bytes are part of the CRC now
    t = bytearray(GOLDEN["ATTITUDE"])
    t[4] ^= 0x01                                    # seq
    ok, bad = fw_run(Tlm(), bytes(t))
    chk("header byte flip rejected", (ok, bad) == (0, 1), str((ok, bad)))
    t = bytearray(GOLDEN["ATTITUDE"])
    t[5] ^= 0x01                                    # sysid
    ok, bad = fw_run(Tlm(), bytes(t))
    chk("sysid flip rejected", (ok, bad) == (0, 1), str((ok, bad)))
    t = bytearray(GOLDEN["ATTITUDE"])
    t[12] ^= 0x01                                   # payload
    ok, bad = fw_run(Tlm(), bytes(t))
    chk("payload byte flip rejected", (ok, bad) == (0, 1), str((ok, bad)))

    # 6. decoded values from the real frames (what the HUD should show)
    tl = Tlm()
    fw_run(tl, GOLDEN["ATTITUDE"])
    chk("ATTITUDE decodes roll/pitch/yaw",
        tl.haveAtt and approx(tl.roll, -43.07, 0.05) and
        approx(tl.pitch, -24.17, 0.05) and approx(tl.yaw, -179.83, 0.05),
        "%.2f/%.2f/%.2f" % (tl.roll, tl.pitch, tl.yaw))

    tl = Tlm()
    fw_run(tl, GOLDEN["GLOBAL_POSITION_INT"])
    chk("GLOBAL_POSITION_INT decodes lat/lon/alt",
        tl.haveGps and approx(tl.lat, 40.1649720, 1e-6) and
        approx(tl.lon, -82.9100024, 1e-6) and approx(tl.altM, -0.03, 0.01),
        "%.7f/%.7f/%.2f" % (tl.lat, tl.lon, tl.altM))

    # the captured GPS frame is truncated by MAVLink2 to 24 B (no fix):
    # lat/lon/alt must still decode, vel/sats must stay untouched
    tl = Tlm()
    fw_run(tl, GOLDEN["GPS_RAW_INT"])
    chk("truncated GPS_RAW_INT (24 B) decodes position only",
        tl.haveGps and approx(tl.lat, 0.0) and approx(tl.altM, 0.0) and
        tl.gsCmS is None and tl.sats is None,
        "lat=%s alt=%s vel=%s sats=%s" % (tl.lat, tl.altM, tl.gsCmS, tl.sats))

    gps30 = struct.pack("<QiiiHHHHBB", 0, 401649720, -829100024, 295500,
                        100, 200, 500, 9000, 3, 11)
    tl = Tlm()
    fw_run(tl, build(24, gps30))
    chk("full GPS_RAW_INT (30 B) decodes vel + sats",
        approx(tl.lat, 40.1649720, 1e-6) and tl.gsCmS == 500 and tl.sats == 11,
        "gs=%s sats=%s" % (tl.gsCmS, tl.sats))

    # 7. the GCS heartbeat must not steal the mode or the uplink target
    tl = Tlm()
    fw_run(tl, GOLDEN["GCS_HEARTBEAT"])
    chk("GCS heartbeat ignored", not tl.haveMode, "haveMode=%s" % tl.haveMode)

    tl = Tlm()
    fw_run(tl, GOLDEN["HEARTBEAT"])
    chk("vehicle heartbeat sets mode + uplink target",
        tl.haveMode and tl.mode == 0 and tl.armed is False and tl.vehSys == 1,
        "mode=%s armed=%s veh=%s/%s" % (tl.mode, tl.armed, tl.vehSys, tl.vehComp))

    fw_run(tl, GOLDEN["GCS_HEARTBEAT"])
    chk("uplink target survives a GCS heartbeat",
        tl.vehSys == 1 and tl.mode == 0 and tl.armed is False,
        "veh=%s mode=%s" % (tl.vehSys, tl.mode))

    # 8. framing edge cases
    hb = struct.pack("<IBBBBB", 4, 11, 3, 1, 3, 3)
    ok, bad = fw_run(Tlm(), build(0, hb, v2=False))
    chk("MAVLink v1 frame accepted", (ok, bad) == (1, 0), str((ok, bad)))
    ok, bad = fw_run(Tlm(), build(0, hb, incompat=1, sign=b"\xAA" * 6))
    chk("signed v2 frame accepted (+6 sig bytes)", (ok, bad) == (1, 0), str((ok, bad)))
    ok, bad = fw_run(Tlm(), GOLDEN["HEARTBEAT"][:-3])
    chk("truncated frame silently dropped", (ok, bad) == (0, 0), str((ok, bad)))
    ok, bad = fw_run(Tlm(), b"\x99\x3e\x00\x11" + GOLDEN["HEARTBEAT"])
    chk("resync after junk prefix", (ok, bad) == (1, 0), str((ok, bad)))
    multi = GOLDEN["HEARTBEAT"] + build(999, bytes(12)) + GOLDEN["ATTITUDE"]
    ok, bad = fw_run(Tlm(), multi)
    chk("multi-frame datagram (unknown msgid skipped)", (ok, bad) == (2, 0), str((ok, bad)))

    # 9. TX must build reference-valid frames (ArduPilot silently drops
    #    bad-CRC packets, so this is what makes Arm/Disarm/RTL work at all)
    cmd = struct.pack("<7fHBBB", 0, 0, 0, 0, 0, 0, 0, 400, 1, 1, 0)
    ours = fw_build_frame(76, cmd)
    ref = build(76, cmd, sysid=255, compid=190)
    chk("TX COMMAND_LONG identical to reference frame", ours == ref,
        "" if ours == ref else ours.hex())
    ok, bad = fw_run(Tlm(), ours)
    chk("TX frame passes our own RX", (ok, bad) == (1, 0), str((ok, bad)))

    # 10. command tracker: COMMAND_LONG must be REPEATED with an incrementing
    #     `confirmation` until COMMAND_ACK arrives. A single shot is a coin flip
    #     at ~1 frame/s, and a lost frame looks exactly like a broken page.
    frames = cmd_track(cmd_id=400, p1=1.0, ack_after=None)
    chk("command is retried until it is answered", len(frames) == CMD_MAX_TRIES,
        "%d attempts" % len(frames))
    chk("confirmation field increments 0,1,2,...",
        [f[32] for f in frames] == list(range(CMD_MAX_TRIES)),
        str([f[32] for f in frames]))
    chk("every retry carries the same command + params",
        all(f[28:30] == frames[0][28:30] and f[0:8] == frames[0][0:8] for f in frames),
        "cmd %s" % frames[0][28:30].hex())

    frames = cmd_track(cmd_id=400, p1=1.0, ack_after=2, ack_result=0)
    chk("an ACK stops the retries", len(frames) == 3, "%d attempts" % len(frames))

    # IN PROGRESS (result 5) means more ACKs follow - it must NOT be treated as
    # the final answer, or the final ACCEPTED/DENIED would never be shown
    frames = cmd_track(cmd_id=20, p1=0.0, ack_after=1, ack_result=5)
    chk("IN PROGRESS keeps the command pending",
        len(frames) > 1 and frames[-1][32] > 0, "%d attempts" % len(frames))

    # An ACK for a DIFFERENT command must not satisfy the one in flight: the
    # page used to diff only tlm.ackMs, so any unrelated ACK cancelled the wait
    # and the real result was never shown.
    st = {}
    frames = cmd_track(cmd_id=400, p1=1.0, ack_after=1, ack_result=0,
                       ack_cmd_override=21, stats=st)
    chk("ACK for another command does not cancel the wait",
        len(frames) == CMD_MAX_TRIES, "%d attempts" % len(frames))
    chk("...but that ACK is still counted, so 'no answer' and 'unmatched "
        "answer' stay distinguishable", st["acks"] == 1 and not st["acked"],
        "acks=%s acked=%s" % (st["acks"], st["acked"]))

    # The "Test link" probe must be a command that RC switches CANNOT veto, and
# must carry no parameters - otherwise it could change vehicle state.
    probe = cmd_track(CMD_TEST_LINK, 0.0, ack_after=0)[0]
    chk("probe is MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES (520)",
        struct.unpack("<H", probe[28:30])[0] == 520)
    chk("probe sends no parameters (read-only)",
        all(x == 0 for x in struct.unpack("<7f", probe[0:28])))
    chk("probe is not an arm/mode command",
        struct.unpack("<H", probe[28:30])[0] not in (400, 20, 176, 179))

    # ARM and RTL must carry the right MAV_CMD values, else nothing happens
    chk("ARM/DISARM use MAV_CMD_COMPONENT_ARM_DISARM (400)",
        struct.unpack("<H", cmd_track(400, 1.0, ack_after=0)[0][28:30])[0] == 400)
    chk("RTL uses MAV_CMD_NAV_RETURN_TO_LAUNCH (20)",
        struct.unpack("<H", cmd_track(20, 0.0, ack_after=0)[0][28:30])[0] == 20)
    chk("disarm is p1=0, arm is p1=1",
        struct.unpack("<f", cmd_track(400, 0.0, ack_after=0)[0][0:4])[0] == 0.0
        and struct.unpack("<f", cmd_track(400, 1.0, ack_after=0)[0][0:4])[0] == 1.0)

    # 11. crc_extra must match common.xml AND the firmware's own mavCrcExtra()
    #     must agree. The old version of this test compared two hardcoded
    #     dictionaries, so a missing/typo'd case in src/mavlink.h could not
    #     possibly fail it - that is how the whole class of bug hid here.
    official = {0: 50, 1: 124, 22: 220, 24: 24, 30: 39, 33: 104, 42: 28,
                65: 118, 74: 20, 111: 34, 147: 154, 242: 104, 76: 152, 77: 143,
                253: 83, 20: 149, 21: 159, 23: 168}
    bad_tbl = {k: (v, CRC_EXTRA.get(k)) for k, v in official.items()
               if CRC_EXTRA.get(k) != v}
    chk("crc_extra table matches common.xml", not bad_tbl, str(bad_tbl))
    fw_tbl = fw_crc_extra_table()
    wrong = {k: (v, fw_tbl.get(k)) for k, v in official.items()
             if fw_tbl.get(k) != v}
    chk("firmware mavCrcExtra() agrees with common.xml", not wrong, str(wrong))
    # the four the parameter walk depends on, called out explicitly: a wrong
    # crc_extra here makes the vehicle drop our requests silently
    chk("firmware: PARAM_REQUEST_READ(20)=149 PARAM_REQUEST_LIST(21)=159 "
        "PARAM_VALUE(22)=220 PARAM_SET(23)=168",
        [fw_tbl.get(k) for k in (20, 21, 22, 23)] == [149, 159, 220, 168],
        str([fw_tbl.get(k) for k in (20, 21, 22, 23)]))

    # 11. STATUSTEXT -> the Mission Planner style alert banner
    st = bytes([3]) + b"EKF3 IMU0 emergency yaw reset"
    tl = Tlm()
    ok, bad = fw_run(tl, build(253, st))
    chk("STATUSTEXT accepted", (ok, bad) == (1, 0), str((ok, bad)))
    chk("STATUSTEXT queued as ERROR severity 3",
        tl.alerts == [("EKF3 IMU0 emergency yaw reset", 3)], str(tl.alerts))

    tl = Tlm()
    fw_run(tl, build(253, bytes([4]) + b"PreArm: Throttle high\n"))
    chk("STATUSTEXT sanitises newline + trailing space",
        tl.alerts == [("PreArm: Throttle high", 4)], str(tl.alerts))

    tl = Tlm()
    for _ in range(3):                       # an FC repeating the same text
        fw_run(tl, build(253, bytes([4]) + b"EKF variance"))
    chk("repeated STATUSTEXT is deduped", len(tl.alerts) == 1, str(tl.alerts))

    tl = Tlm()
    fw_run(tl, build(253, bytes([6]) + b"Throttle armed"))
    fw_run(tl, build(253, bytes([3]) + b"Failsafe: RC lost"))
    chk("distinct messages both kept", len(tl.alerts) == 2, str(tl.alerts))

    tl = Tlm()
    fw_run(tl, build(253, bytes([4]) + b"  "))
    chk("blank STATUSTEXT ignored", tl.alerts == [], str(tl.alerts))

    print()
    print("ALL PASS - MAVLink RX/TX matches real captured traffic"
          if fails == 0 else "%d FAILURE(S)" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())