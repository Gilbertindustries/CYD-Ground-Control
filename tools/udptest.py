#!/usr/bin/env python3
"""UDP beacon for testing the CYD GCS receive path.

Run this on a computer on the SAME WiFi as the CYD, then watch the CYD's
Telemetry menu status footer:

    python udptest.py            -> broadcast (255.255.255.255 + subnet bcast)
    python udptest.py 10.0.0.255 -> explicit subnet broadcast
    python udptest.py 10.0.0.42  -> unicast straight to the CYD's IP

Expected on the CYD:
  "status: pkts N" climbing      -> raw datagrams arrive (counter works)
  "status: recv <your pc ip>"    -> a MAVLink HEARTBEAT parsed too (full chain)

If the count stays at 0 the CYD is not on this network / isolation is on /
its WiFi is down - check Info page for SSID + IP first.
"""
import socket, sys, time

PORT = 14550
SECONDS = 30
RATE = 5                      # packets per second


def crc_accum(b, crc):
    tmp = (b ^ (crc & 0xFF)) & 0xFF
    tmp ^= (tmp << 4) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def heartbeat(seq):
    """Valid MAVLink2 HEARTBEAT (sysid 1) so the CYD's parser accepts it."""
    pl = bytes([0, 0, 0, 0,       # custom_mode = STABILIZE
                1,                # type: quadrotor
                3,                # autopilot: ArduPilot
                0,                # base_mode: not armed
                3,                # system_status: ACTIVE
                3])               # mavlink_version
    hdr = bytes([0xFD, 9, 0, 0, seq & 0xFF, 1, 1, 0, 0, 0])
    crc = 0xFFFF
    for b in pl:
        crc = crc_accum(b, crc)
    for b in (0, 0, 0):           # msgid 0
        crc = crc_accum(b, crc)
    crc = crc_accum(50, crc)      # crc_extra for HEARTBEAT
    return hdr + pl + bytes([crc & 0xFF, crc >> 8])


def main():
    target = sys.argv[1] if len(sys.argv) > 1 else "255.255.255.255"
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    targets = [target]
    if target == "255.255.255.255":
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        # also try the subnet-directed broadcast (some APs drop limited bcast)
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.connect(("8.8.8.8", 80))          # route lookup only
            local = probe.getsockname()[0]
        finally:
            probe.close()
        parts = local.split(".")
        if len(parts) == 4:
            targets.append(".".join(parts[:3] + ["255"]))

    print(f"Sending UDP {PORT} -> {', '.join(targets)} for {SECONDS}s "
          f"at {RATE} Hz. Watch the CYD Telemetry footer.")
    t0 = time.time()
    n = 0
    while time.time() - t0 < SECONDS:
        data = (heartbeat(n) if n % RATE == 0
                else b"CYDTEST " + str(n).encode())
        for t in targets:
            s.sendto(data, (t, PORT))
        n += 1
        time.sleep(1.0 / RATE)
    print(f"done - {n} rounds sent ({len(targets)} target(s))")


if __name__ == "__main__":
    main()
