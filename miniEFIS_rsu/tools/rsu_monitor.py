#!/usr/bin/env python3
"""
Show what the RSU sends: differential pressure, the airspeed it
means at sea level, its status, and the heartbeat. For bench checks and
for calibrating against a manometer. With a GPS receiver fitted, a second
line shows the GPS node: fix, position, speed, track, altitude, satellites.

    python3 tools/rsu_monitor.py                       # socketcan can0
    python3 tools/rsu_monitor.py -i slcan -c /dev/ttyACM0
"""

import argparse
import math
import struct
import time

import can

ID_DIFF, ID_HEARTBEAT = 0x100, 0x703
ID_GPS_POS, ID_GPS_VEL, ID_GPS_ALT, ID_GPS_QUAL, ID_GPS_HEARTBEAT = 0x200, 0x201, 0x202, 0x203, 0x702
FIX_TYPES = {0: "no fix", 2: "2D", 3: "3D", 4: "3D+SBAS", 5: "RTK"}
STATES = {0: "booting", 1: "running", 2: "degraded", 3: "fault"}
RHO0 = 1.225  # kg/m^3, ISA sea level


def gps_line(gps):
    """One line from the latest GPS frames."""
    parts = []
    if ID_GPS_VEL in gps:
        speed, track, _, seq, fix = struct.unpack("<HHhBB", gps[ID_GPS_VEL])
        parts.append(f"GPS {FIX_TYPES.get(fix, fix)} #{seq:3d}")
        if speed != 0xFFFF:
            parts.append(f"gs {speed / 100 * 1.943844:5.1f} kt")
        if track != 0xFFFF:
            parts.append(f"trk {track / 100:5.1f}")
    if ID_GPS_POS in gps:
        lat, lon = struct.unpack("<ii", gps[ID_GPS_POS])
        if lat != -0x80000000:
            parts.append(f"{lat / 1e7:.6f} {lon / 1e7:.6f}")
    if ID_GPS_ALT in gps:
        alt = struct.unpack("<i", gps[ID_GPS_ALT][:4])[0]
        if alt != -0x80000000:
            parts.append(f"alt {alt / 1000:.1f} m")
    if ID_GPS_QUAL in gps:
        sats, hdop = gps[ID_GPS_QUAL][0], gps[ID_GPS_QUAL][1]
        parts.append(f"sats {sats if sats != 0xFF else '-'}"
                     + (f" hdop {hdop / 10:.1f}" if hdop != 0xFF else ""))
    if ID_GPS_HEARTBEAT in gps:
        state = gps[ID_GPS_HEARTBEAT][0]
        parts.append(f"[{STATES.get(state, state)}]")
    return "  ".join(parts) or "GPS: nothing yet"


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("-i", "--interface", default="socketcan")
    p.add_argument("-c", "--channel", default="can0")
    p.add_argument("-b", "--bitrate", type=int, default=500000)
    args = p.parse_args()

    kwargs = {"interface": args.interface, "channel": args.channel}
    if args.interface != "socketcan":
        kwargs["bitrate"] = args.bitrate
    bus = can.Bus(**kwargs)
    bus.set_filters([{"can_id": i, "can_mask": 0x7FF, "extended": False}
                     for i in (ID_DIFF, ID_HEARTBEAT, ID_GPS_POS, ID_GPS_VEL, ID_GPS_ALT,
                               ID_GPS_QUAL, ID_GPS_HEARTBEAT)])

    last_seq = None
    gaps = 0
    heartbeat = "no heartbeat yet"
    gps = {}
    gps_seen = False
    window, window_start = [], time.monotonic()
    try:
        while True:
            msg = bus.recv(1.0)
            if msg is None:
                print("\rno frames                                                    ", end="")
                continue
            if msg.arbitration_id == ID_HEARTBEAT and len(msg.data) == 8:
                state, device, version, uptime = struct.unpack("<BBHI", msg.data)
                heartbeat = (f"{STATES.get(state, state)}, v{version >> 8}.{version & 0xFF}, "
                             f"up {uptime} s")
                continue
            if msg.arbitration_id in (ID_GPS_POS, ID_GPS_VEL, ID_GPS_ALT, ID_GPS_QUAL,
                                      ID_GPS_HEARTBEAT) and len(msg.data) == 8:
                gps[msg.arbitration_id] = bytes(msg.data)
                if not gps_seen:
                    gps_seen = True
                    print()
                continue
            if msg.arbitration_id != ID_DIFF or len(msg.data) != 8:
                continue
            pressure, temp, status, seq = struct.unpack("<ihBB", msg.data)
            if last_seq is not None and seq != (last_seq + 1) & 0xFF:
                gaps += 1
            last_seq = seq
            flags = []
            if status & 1:
                flags.append("SENSOR FAULT")
            if status & 2:
                flags.append("OVER RANGE")
            if pressure == -0x80000000:
                text = "  --- Pa"
            else:
                pa = pressure / 100.0
                window.append(pa)
                ias = math.sqrt(2 * max(pa, 0.0) / RHO0)
                text = f"{pa:8.2f} Pa  {ias * 1.943844:6.1f} kt  {ias * 3.6:6.1f} km/h"
            if time.monotonic() - window_start >= 1.0 and window:
                mean = sum(window) / len(window)
                sd = math.sqrt(sum((x - mean) ** 2 for x in window) / len(window))
                text += f"  1 s mean {mean:8.2f} sd {sd:5.2f}"
                window, window_start = [], time.monotonic()
            line = f"{text}  {' '.join(flags) or 'ok'}  seq gaps {gaps}  [{heartbeat}]   "
            if gps_seen:
                print(f"\x1b[1A\r{line}\n\r{gps_line(gps)}   ", end="", flush=True)
            else:
                print(f"\r{line}", end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
