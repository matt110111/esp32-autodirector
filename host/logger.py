#!/usr/bin/env python3
"""Stub host logger for the Auto-Director satellites (build-order stage 3).

Listens for the UDP/JSON bearing reports both units emit, prints them, and
— when geometry for both units is configured — intersects the two bearings
into a room XY estimate.

Usage:
    python3 logger.py                      # log only
    python3 logger.py --geometry geom.json # log + triangulate

geom.json (room frame, meters; theta = unit boresight heading, deg CCW from
room +x; bearings arrive in unit body frame where 90 deg = boresight):
    {
      "A": {"x": 0.0, "y": 0.0, "theta": 90.0},
      "B": {"x": 4.2, "y": 0.0, "theta": 90.0}
    }

Stdlib only. The real host (face rec, PTZ control) replaces this.
"""

import argparse
import json
import math
import socket
import time

DEFAULT_PORT = 8830
STALE_S = 1.0  # only fuse reports this fresh


def bearing_to_room(unit_geom, bearing_deg):
    """Unit body bearing -> room-frame ray direction (unit vector).

    Body frame: +x = East mic axis, 90 deg = boresight (+y). A unit whose
    boresight points along room direction theta has its body +x at
    theta - 90.
    """
    room_deg = unit_geom["theta"] - 90.0 + bearing_deg
    rad = math.radians(room_deg)
    return math.cos(rad), math.sin(rad)


def intersect(p1, d1, p2, d2):
    """Intersect rays p + t*d (t >= 0). Returns (x, y) or None."""
    det = d1[0] * (-d2[1]) - d1[1] * (-d2[0])
    if abs(det) < 1e-6:
        return None  # parallel
    rx, ry = p2[0] - p1[0], p2[1] - p1[1]
    t1 = (rx * (-d2[1]) - ry * (-d2[0])) / det
    t2 = (d1[0] * ry - d1[1] * rx) / det
    if t1 < 0 or t2 < 0:
        return None  # intersection behind a unit (rear-hemisphere ghost)
    return p1[0] + t1 * d1[0], p1[1] + t1 * d1[1]


def candidate_bearings(report):
    """Primary bearing plus the front-back mirror when present (2-mic)."""
    out = [report["bearing_deg"]]
    if "bearing2_deg" in report:
        out.append(report["bearing2_deg"])
    return out


def in_front(unit_geom, pt):
    """Wall-mount rule (PLAN.md): the rear hemisphere is a wall, so a valid
    talker position lies in the unit's boresight half-plane."""
    rad = math.radians(unit_geom["theta"])
    dx, dy = pt[0] - unit_geom["x"], pt[1] - unit_geom["y"]
    return dx * math.cos(rad) + dy * math.sin(rad) > 0


def fuse(geometry, latest):
    """Try all bearing-candidate combinations; keep front-hemisphere hits."""
    if len(latest) < 2:
        return []
    (ua, ra), (ub, rb) = sorted(latest.items())[:2]
    ga, gb = geometry[ua], geometry[ub]
    pa, pb = (ga["x"], ga["y"]), (gb["x"], gb["y"])
    hits = []
    for ba in candidate_bearings(ra):
        for bb in candidate_bearings(rb):
            pt = intersect(pa, bearing_to_room(ga, ba),
                           pb, bearing_to_room(gb, bb))
            if pt is not None and in_front(ga, pt) and in_front(gb, pt):
                hits.append(pt)
    return hits


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--geometry", help="JSON file with unit poses")
    args = ap.parse_args()

    geometry = None
    if args.geometry:
        with open(args.geometry) as f:
            geometry = json.load(f)
        print(f"geometry loaded: {geometry}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    print(f"listening on udp/{args.port}")

    latest = {}  # unit -> (report, recv_time)

    while True:
        data, addr = sock.recvfrom(2048)
        try:
            r = json.loads(data.decode())
        except (ValueError, UnicodeDecodeError):
            print(f"bad packet from {addr}: {data[:80]!r}")
            continue

        unit = r.get("unit", "?")
        print(f"[{unit}] seq={r.get('seq')} bearing={r.get('bearing_deg')} "
              f"conf={r.get('conf')} vad={r.get('vad')} "
              f"level={r.get('level_db')}dB")

        now = time.monotonic()
        latest[unit] = (r, now)

        if geometry and len(latest) >= 2:
            fresh = {u: rep for u, (rep, t) in latest.items()
                     if now - t < STALE_S and u in geometry}
            hits = fuse(geometry, fresh)
            if hits:
                pts = ", ".join(f"({x:.2f}, {y:.2f})" for x, y in hits)
                print(f"  XY candidate(s): {pts}")


if __name__ == "__main__":
    main()
