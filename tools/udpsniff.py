#!/usr/bin/env python3
"""Show WHO sends MAVLink telemetry to a UDP port (default 14550).

Close any running GCS first - only one program can own the port.
Run it for ~10 s while the vehicle/backpack is live. It prints each
sender's IP, packet rate and whether payloads look like MAVLink.

How to read the result (compare with the CYD's IP on the Info page):
  sender is 192.168.4.x  -> backpack runs its OWN hotspot; the CYD must
                            join that network too (Known networks -> add)
  sender on your LAN     -> same network as the PC; if the CYD still shows
                            0 pkts, check AP isolation / guest network /
                            that the CYD really is on that SSID (Info page)
"""
import socket, sys, time

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 14550
SECONDS = 10

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.bind(("", PORT))
except OSError as e:
    sys.exit(f"cannot bind UDP {PORT} - close the GCS/other listener first ({e})")
s.settimeout(1.0)

senders = {}
t0 = time.time()
print(f"Listening on UDP {PORT} for {SECONDS}s ...")
while time.time() - t0 < SECONDS:
    try:
        data, addr = s.recvfrom(2048)
    except socket.timeout:
        continue
    info = senders.setdefault(addr[0], {"n": 0, "mav": 0, "first": None})
    info["n"] += 1
    if data[:1] in (b"\xfd", b"\xfe"):
        info["mav"] += 1
    if info["first"] is None:
        info["first"] = data[:16].hex(" ")

if not senders:
    print("NO packets - nothing on this network is sending to port "
          f"{PORT}. Check the backpack's link mode / target settings.")
else:
    print(f"{'sender':<16} {'rate':>9} {'mavlink':>8}  first bytes")
    for ip, i in sorted(senders.items(), key=lambda kv: -kv[1]["n"]):
        print(f"{ip:<16} {i['n']/SECONDS:>7.1f}/s {i['mav']:>7}  {i['first']}")
