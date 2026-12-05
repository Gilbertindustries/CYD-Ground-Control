#!/usr/bin/env python3
"""Prove whether the GCS -> vehicle (UPLINK) direction works over the ELRS
backpack, independently of the CYD firmware.

Why this exists: telemetry (downlink) flowing tells you nothing about the
uplink. On an ELRS link the two directions are configured separately, and a
downlink-only setup looks exactly like a broken ground station - which is how
several rounds of firmware work got spent on the wrong side of the radio.

This script is the control experiment. It sends the three uplink probes the
firmware depends on and reports, frame by frame, what came back:

    1. PARAM_REQUEST_READ  index N    -> expect PARAM_VALUE index N
    2. PARAM_REQUEST_LIST             -> expect a run of PARAM_VALUEs
    3. COMMAND_LONG (DISARM, retried) -> expect COMMAND_ACK

Reading the result:

    probes answered  -> the uplink is fine; the fault is in the CYD
    nothing answered -> the uplink is NOT working. Firmware cannot fix it:
                        fix the radio / FC serial config first.

Turn the CYD (and any other GCS) OFF while this runs - only one process can
receive the backpack's broadcast on port 14550.

    py tools/uplink_test.py                 # auto-learn the vehicle id
    py tools/uplink_test.py --index 40
    py tools/uplink_test.py --no-command    # read-only probes, sends no DISARM

Requires pymavlink:  py -m pip install pymavlink
"""
import argparse
import sys
import time

try:
    from pymavlink import mavutil
except ImportError:
    sys.exit("pymavlink is not installed:  py -m pip install pymavlink")

MAV_CMD_COMPONENT_ARM_DISARM = 400


def describe(msg):
    """one-line summary of a reply, with the fields that matter"""
    t = msg.get_type()
    if t == "PARAM_VALUE":
        return "PARAM_VALUE   index %-4u count %-4u  %-16s = %s" % (
            msg.param_index, msg.param_count, msg.param_id, msg.param_value)
    if t == "COMMAND_ACK":
        return "COMMAND_ACK   cmd %-5u result %u" % (msg.command, msg.result)
    if t == "HEARTBEAT":
        return "HEARTBEAT     type %u autopilot %u armed %u" % (
            msg.type, msg.autopilot, (msg.base_mode >> 7) & 1)
    if t == "STATUSTEXT":
        return "STATUSTEXT   [%u] %s" % (msg.severity, msg.text)
    return t
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=14550,
                    help="UDP port the backpack broadcasts to (default 14550)")
    ap.add_argument("--index", type=int, default=40,
                    help="parameter index to request by number (default 40)")
    ap.add_argument("--seconds", type=float, default=6.0,
                    help="how long to listen after each probe (default 6)")
    ap.add_argument("--no-command", action="store_true",
                    help="skip the COMMAND_LONG probe (nothing that could "
                         "change vehicle state is sent)")
    args = ap.parse_args()

    print("Looking for telemetry on UDP %u ..." % args.port)
    print("(close the CYD / any other GCS on this port first)\n")
    mav = mavutil.mavlink_connection("udpin:0.0.0.0:%u" % args.port)
    try:
        mav.wait_heartbeat(timeout=30)
    except Exception:
        sys.exit("no HEARTBEAT within 30 s - telemetry is not reaching this PC.\n"
                 "Check the backpack broadcasts MAVLink to port %u and that no\n"
                 "other GCS holds the port." % args.port)

    sysid, compid = mav.target_system, mav.target_component
    print("vehicle sysid/compid = %u/%u\n" % (sysid, compid))

    sent = {"PARAM_REQUEST_READ": 0, "PARAM_REQUEST_LIST": 0, "COMMAND_LONG": 0}
    got = {"PARAM_VALUE": 0, "COMMAND_ACK": 0}

    def pump(seconds):
        """listen for `seconds`, printing replies; returns how many landed"""
        t0 = time.time()
        n = 0
        while time.time() - t0 < seconds:
            msg = mav.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            t = msg.get_type()
            if t not in ("PARAM_VALUE", "COMMAND_ACK"):
                continue            # ignore the telemetry firehose
            got[t] = got.get(t, 0) + 1
            n += 1
            print("   <- %s" % describe(msg))
        if not n:
            print("   <- (nothing)")
        return n

    # ---- probe 1: read one parameter BY INDEX -------------------------------
    print("PROBE 1  PARAM_REQUEST_READ index %u" % args.index)
    before = got["PARAM_VALUE"]
    mav.mav.param_request_read_send(sysid, compid, b"", args.index)
    sent["PARAM_REQUEST_READ"] += 1
    pump(args.seconds)
    p1 = got["PARAM_VALUE"] - before
    print("   %s\n" % ("ANSWERED" if p1 else "NO ANSWER"))

    # ---- probe 2: request the whole table ----------------------------------
    print("PROBE 2  PARAM_REQUEST_LIST")
    before = got["PARAM_VALUE"]
    mav.mav.param_request_list_send(sysid, compid)
    sent["PARAM_REQUEST_LIST"] += 1
    pump(args.seconds * 2)
    p2 = got["PARAM_VALUE"] - before
    print("   %s\n" % ("ANSWERED (%d params)" % p2 if p2 else "NO ANSWER"))

    # ---- probe 3: a command that always gets an ACK -------------------------
    p3 = 0
    if args.no_command:
        print("PROBE 3  skipped (--no-command)\n")
    else:
        print("PROBE 3  COMMAND_LONG 400 (DISARM) x3, confirmation 0..2")
        before = got["COMMAND_ACK"]
        for conf in range(3):
            mav.mav.command_long_send(sysid, compid,
                                      MAV_CMD_COMPONENT_ARM_DISARM, conf,
                                      0, 0, 0, 0, 0, 0, 0)   # param1 = 0: DISARM
            sent["COMMAND_LONG"] += 1
            pump(args.seconds / 3.0)
            if got["COMMAND_ACK"] > before:
                break                   # answered: stop resending
        p3 = got["COMMAND_ACK"] - before
        print("   %s\n" % ("ANSWERED" if p3 else "NO ANSWER"))

    # ---- verdict -----------------------------------------------------------
    print("=" * 64)
    print("sent: " + (", ".join("%s x%d" % (k, v)
                                for k, v in sent.items() if v) or "nothing"))
    print("got : " + (", ".join("%s x%d" % (k, v)
                                for k, v in got.items() if v) or "nothing"))
    print()
    ok = bool(p1 or p2 or p3)
    if ok:
        print("VERDICT: the uplink WORKS - the vehicle answered this PC.")
        print("         The radio link is therefore fine, so the fault is in the")
        print("         CYD firmware or the address it sends to. Compare the")
        print("         CYD's `tgt` line with the backpack IP this PC replied to.")
    else:
        print("VERDICT: the uplink does NOT work - nothing answered, even from")
        print("         a PC sending correctly-formed MAVLink. This is NOT a CYD")
        print("         firmware problem: no ground station can command a vehicle")
        print("         it cannot reach. Fix, in this order:")
        print("           1. ELRS Lua -> Backpack -> Link Mode = MAVLink")
        print("           2. ELRS Lua -> Backpack -> Telemetry = WiFi")
        print("           3. the FC serial port wired to the RX: SERIALn_PROTOCOL")
        print("              = 2 (MAVLink2), matching baud, and a real telemetry")
        print("              port - not the RC input pin")
        print()
        print("         Interference is ruled OUT by this test: the downlink")
        print("         arrived perfectly, so the RF link carries data fine.")
        print("         Bandwidth is not the issue either - one request frame")
        print("         every 1.2 s is ~13 bytes/s.")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())