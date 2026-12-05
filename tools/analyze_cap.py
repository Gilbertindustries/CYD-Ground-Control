#!/usr/bin/env python3
"""Identify the protocol in capture.bin (from udpdump.py) and explain why the
CYD's MAVLink parser reports ok=0/bad=N. Tests: firmware-exact parse, prefix
stripping, crc_extra brute-force (dialect mismatch), CRSF CRC8, MSP."""
import os
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "capture.bin")
raw = open(path, "rb").read()

recs, off = [], 0
while off + 12 <= len(raw):
    ln = int.from_bytes(raw[off:off + 4], "little")
    ip = ".".join(str(b) for b in raw[off + 8:off + 12])
    off += 12
    if off + ln > len(raw):
        break
    recs.append((ip, raw[off:off + ln]))
    off += ln

print(f"datagrams={len(recs)}")
if not recs:
    sys.exit("EMPTY CAPTURE - telemetry was not flowing; rerun udpdump.py")
sizes = sorted(len(p) for _, p in recs)
print(f"size min/med/max = {sizes[0]}/{sizes[len(sizes) // 2]}/{sizes[-1]}")
print(f"senders = {sorted({ip for ip, _ in recs})}")
print(f"first-byte histogram = {Counter(p[:1].hex() for _, p in recs if p).most_common(10)}")
for i, (_, p) in enumerate(recs[:4]):
    print(f"dump#{i} len={len(p)}: {p[:72].hex(' ')}")


def fw_acc(b, crc):
    tmp = (b ^ (crc & 0xFF)) & 0xFF
    tmp ^= (tmp << 4) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


CE = {0: 50, 1: 124, 24: 24, 30: 39, 33: 104, 42: 28, 65: 118, 74: 20,
      111: 34, 147: 154, 242: 104, 253: 83,
      20: 149, 21: 159, 22: 220, 23: 168, 76: 152, 77: 143}


def parse(buf, ce_tab=CE):
    ok = bad = 0
    bad_off = []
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
        inc = buf[i + 2] if stx == 0xFD else 0
        frame = hdr + plen + 2 + (6 if inc & 1 else 0)
        if plen > 200 or i + frame > n:
            i += 1
            continue
        if stx == 0xFE:
            msgid, pl = buf[i + 5], buf[i + 6:i + 6 + plen]
        else:
            msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
            pl = buf[i + 10:i + 10 + plen]
        crc = 0xFFFF
        for b in pl:
            crc = fw_acc(b, crc)
        ms = [msgid] if stx == 0xFE else [msgid & 255, (msgid >> 8) & 255, (msgid >> 16) & 255]
        for m in ms:
            crc = fw_acc(m, crc)
        ce = ce_tab.get(msgid, 0)
        crc = fw_acc(ce, crc)
        rx = buf[i + hdr + plen] | (buf[i + hdr + plen + 1] << 8)
        if crc == rx:
            ok += 1
        elif ce:
            bad += 1
            bad_off.append(i)
        i += frame
    return ok, bad, bad_off


def brute_ce(buf, i):
    """For the frame at i: which crc_extra 0..255 would validate it?"""
    stx, plen = buf[i], buf[i + 1]
    hdr = 6 if stx == 0xFE else 10
    if stx == 0xFE:
        msgid, pl = buf[i + 5], buf[i + 6:i + 6 + plen]
    else:
        msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
        pl = buf[i + 10:i + 10 + plen]
    rx = buf[i + hdr + plen] | (buf[i + hdr + plen + 1] << 8)
    ms = [msgid] if stx == 0xFE else [msgid & 255, (msgid >> 8) & 255, (msgid >> 16) & 255]
    for ce in range(256):
        crc = 0xFFFF
        for b in pl:
            crc = fw_acc(b, crc)
        for m in ms:
            crc = fw_acc(m, crc)
        crc = fw_acc(ce, crc)
        if crc == rx:
            return msgid, ce
    return None


# ---- pre-fix counters (reproduces the old bug: header bytes not hashed) ----
tok = tbad = start_magic = 0
first_bad_off = []
for _, p in recs:
    if p[:1] in (b"\xfd", b"\xfe"):
        start_magic += 1
    o, b, offl = parse(p)
    tok += o
    tbad += b
    if offl and not first_bad_off:
        first_bad_off = offl[:8]
print(f"legacy pre-fix parse: ok={tok} bad={tbad}   "
      f"datagrams starting FD/FE = {start_magic}/{len(recs)}")
if first_bad_off:
    print(f"first bad-candidate offsets within its datagram: {first_bad_off}")

# ---- hypothesis: fixed prefix before the frames (strip k, re-parse) --------
best_k, best_ok = -1, 0
for k in range(0, 17):
    s = sum(parse(p[k:])[0] for _, p in recs)
    if s > best_ok:
        best_k, best_ok = k, s
print(f"best prefix-strip: k={best_k} -> ok={best_ok}")

# ---- hypothesis: standard frames but wrong crc_extra (dialect) -------------
for _, p in recs:
    if p[:1] == b"\xfd" and len(p) >= 14 and p[1] <= 200 and 12 + p[1] <= len(p):
        r = brute_ce(p, 0)
        print(f"first FD-at-0 frame: brute-force result={r} "
              f"(our table: {CE.get(r[0]) if r else 'n/a'})")
        break
for _, p in recs:
    if p[:1] == b"\xfe" and len(p) >= 8 and p[1] <= 200 and 8 + p[1] <= len(p):
        r = brute_ce(p, 0)
        print(f"first FE-at-0 frame: brute-force result={r} "
              f"(our table: {CE.get(r[0]) if r else 'n/a'})")
        break

# ---- hypothesis: CRSF frames ([len][dest..payload][crc8 poly D5]) ---------
def crc8_d5(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


crsf_frames = crsf_dgrams = 0
for _, p in recs:
    pos, hit = 0, 0
    while pos < len(p):
        flen = p[pos]
        if flen < 2 or pos + 1 + flen > len(p):
            break
        if crc8_d5(p[pos + 1:pos + flen]) == p[pos + flen]:
            hit += 1
            pos += 1 + flen
        else:
            break
    if hit:
        crsf_dgrams += 1
        crsf_frames += hit
print(f"CRSF: {crsf_frames} valid CRC8 frames across {crsf_dgrams}/{len(recs)} datagrams")

# ---- hypothesis: MSP ($M< / $M>) ------------------------------------------
msp = sum(1 for _, p in recs if p[:3] in (b"$M<", b"$M>"))
print(f"MSP-looking datagrams: {msp}")

# ---- verdict: does the stream validate under the SPEC CRC coverage? --------
spec_ok = 0
for _, p in recs:
    if p[:1] != b"\xfd":
        continue
    plen = p[1]
    if 12 + plen > len(p):
        continue
    mid = p[7] | (p[8] << 8) | (p[9] << 16)
    if mid not in CE:
        continue
    crc = 0xFFFF
    for b in p[1:10]:
        crc = fw_acc(b, crc)
    for b in p[10:10 + plen]:
        crc = fw_acc(b, crc)
    crc = fw_acc(CE[mid], crc)
    if crc == (p[10 + plen] | (p[11 + plen] << 8)):
        spec_ok += 1
print(f"spec coverage (header+payload+crc_extra) valid: {spec_ok} frame(s)")
print("VERDICT:", "standard MAVLink v2 - firmware CRC coverage was the bug"
      if spec_ok else "NOT standard MAVLink - investigate the dumps above")
