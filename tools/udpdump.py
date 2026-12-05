#!/usr/bin/env python3
"""Capture raw UDP telemetry datagrams to capture.bin for offline analysis.

Close any other listener (real GCS) first, run for ~10 s while telemetry
flows, then the file is analyzed to see exactly why the CYD rejects frames.

    python udpdump.py [port]
"""
import os
import socket
import sys
import time

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 14550
SECONDS = 10
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "capture.bin")

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.bind(("", PORT))
except OSError as e:
    sys.exit(f"cannot bind UDP {PORT} - close the GCS/other listener first ({e})")
s.settimeout(1.0)

recs = []
t0 = time.time()
print(f"Listening on UDP {PORT} for {SECONDS}s ...")
while time.time() - t0 < SECONDS:
    try:
        data, addr = s.recvfrom(65535)
    except socket.timeout:
        continue
    recs.append((addr[0], time.time() - t0, data))

with open(OUT, "wb") as f:
    for ip, ts, data in recs:
        # record: 4B len | 4B ts*1000 | 4B ip | payload
        ipn = int.from_bytes(bytes(int(p) for p in ip.split(".")), "big")
        f.write(len(data).to_bytes(4, "little") +
                int(ts * 1000).to_bytes(4, "little") +
                ipn.to_bytes(4, "big") + data)

print(f"saved {len(recs)} datagrams -> {OUT}")
if recs:
    sizes = sorted(len(d) for _, _, d in recs)
    print(f"size min/med/max: {sizes[0]}/{sizes[len(sizes)//2]}/{sizes[-1]}")
    print(f"senders: {sorted({ip for ip, _, _ in recs})}")
    print(f"first bytes of #1: {recs[0][2][:24].hex(' ')}")
    starts = {}
    for _, _, d in recs:
        starts[d[:1].hex()] = starts.get(d[:1].hex(), 0) + 1
    print(f"first-byte histogram: {starts}")
