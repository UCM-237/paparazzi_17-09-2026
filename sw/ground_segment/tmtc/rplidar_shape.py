#!/usr/bin/python3
"""Show the RPLIDAR scan of a rover on the PprzGCS map.

Listens on the Ivy bus to the RPLIDAR telemetry of one aircraft (minimum
distance per sector, body frame) and to its pose (ground FLIGHT_PARAM from the
server), and publishes ground SHAPE messages that PprzGCS draws on the map:

 - a polygon with the free space around the rover: each vertex at the distance
   measured in its sector, or at --max-range when the sector has no return;
 - with --points, a small circle at every return.

The shapes are deleted when the lidar stops scanning or its telemetry stops,
and when this program exits. PprzGCS keeps shapes by id: use --id to run one
instance per aircraft (each instance uses --id and, with --points, the ids that
follow it).

  rplidar_shape.py -a <ac_id> [-b <ivy bus>] [--id 200] [--points] [--max-range 12]
"""

import argparse
import math
import os
import signal
import sys
import threading
import time

HOME = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
os.environ.setdefault("PAPARAZZI_HOME", HOME)
os.environ.setdefault("PAPARAZZI_SRC", os.environ["PAPARAZZI_HOME"])
sys.path.insert(0, os.path.join(os.environ["PAPARAZZI_SRC"], "sw", "lib", "python"))
from pprzground import ivybus  # noqa: E402
from pprzground.messages import MessageClass  # noqa: E402

EARTH_RADIUS = 6378137.0
SCANNING = 3          # RPLIDAR status
STALE = 2.0           # s without RPLIDAR before the shapes are deleted
OPACITY = {"transparent": 0, "light": 1, "medium": 2, "opaque": 3}


def offset(lat, lon, north, east):
    """lat, lon [deg] moved by north, east [m] (flat earth, fine for a few tens of metres)"""
    dlat = math.degrees(north / EARTH_RADIUS)
    dlon = math.degrees(east / (EARTH_RADIUS * math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


def scan_points(lat, lon, heading_deg, distances_mm, max_range):
    """(lat, lon, hit) of each sector; sector i is centred on i*360/n deg from the heading, clockwise"""
    n = len(distances_mm)
    out = []
    for i, d in enumerate(distances_mm):
        hit = d > 0
        r = d / 1000. if hit else max_range
        a = math.radians(heading_deg + i * 360. / n)
        p = offset(lat, lon, r * math.cos(a), r * math.sin(a))
        out.append((p[0], p[1], hit))
    return out


class ScanShapes:
    def __init__(self, o):
        self.o = o
        self.ground = MessageClass("ground")
        self.tm = MessageClass("telemetry")
        self.pose = None            # (lat, lon, heading)
        self.last_scan = 0.
        self.shown = set()          # shape ids currently on the map
        self.lock = threading.Lock()

    # --- SHAPE messages ---

    def send_shape(self, sid, shape, lats, lons, radius=0., status=0, line=None, fill=None, text=""):
        values = [
            ("id", ("int", sid)),
            ("linecolor", ("string", line or self.o.color)),
            ("fillcolor", ("string", fill or self.o.color)),
            ("opacity", ("int", OPACITY[self.o.opacity])),
            ("shape", ("int", shape)),          # 0 circle, 1 polygon, 2 line
            ("status", ("int", status)),        # 0 create/update, 1 delete
            ("latarr", ("array", [("int32", int(round(v * 1e7))) for v in lats])),
            ("lonarr", ("array", [("int32", int(round(v * 1e7))) for v in lons])),
            ("radius", ("float", radius)),
            ("text", ("string", text or " ")),  # an empty string would drop the field
        ]
        ivybus.message_send(self.ground, "ground", "SHAPE", values)

    def delete(self, ids):
        for sid in sorted(ids):
            self.send_shape(sid, 1, [0.], [0.], status=1)
        self.shown -= set(ids)

    def clear(self):
        with self.lock:
            self.delete(set(self.shown))

    # --- Ivy callbacks ---

    def on_flight_param(self, sender, values):
        v = dict(values)
        if not v or v["ac_id"][1] != self.o.a:
            return
        with self.lock:
            self.pose = (v["lat"][1], v["long"][1], v["heading"][1])

    def on_rplidar(self, sender, values):
        if sender != self.o.a or not values:
            return
        v = dict(values)
        with self.lock:
            if v["status"][1] != SCANNING or self.pose is None:
                self.delete(set(self.shown))
                return
            self.last_scan = time.time()
            dist = [e[1] for e in v["distances"][1]]
            lat, lon, heading = self.pose
            pts = scan_points(lat, lon, heading, dist, self.o.max_range)
            now = set()
            self.send_shape(self.o.id, 1, [p[0] for p in pts], [p[1] for p in pts],
                            text="lidar %s" % self.o.a if self.o.label else "")
            now.add(self.o.id)
            if self.o.points:
                for k, p in enumerate(pts):
                    if p[2]:
                        sid = (self.o.id + 1 + k) % 256
                        self.send_shape(sid, 0, [p[0]], [p[1]], radius=self.o.point_radius,
                                        line=self.o.point_color, fill=self.o.point_color)
                        now.add(sid)
            self.delete(self.shown - now)
            self.shown = now

    def watchdog(self):
        with self.lock:
            if self.shown and time.time() - self.last_scan > STALE:
                self.delete(set(self.shown))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("-a", required=True, help="aircraft id (ac_id)")
    ap.add_argument("-b", default=ivybus.default_ivy_bus(), help="ivy bus (default %(default)s)")
    ap.add_argument("--id", type=int, default=200, help="SHAPE id of the scan polygon (0-255, default %(default)s)")
    ap.add_argument("--max-range", type=float, default=12., help="radius drawn for sectors without return [m]")
    ap.add_argument("--color", default="#00b4ff", help="polygon colour (name or #rrggbb)")
    ap.add_argument("--opacity", choices=list(OPACITY), default="light", help="fill opacity")
    ap.add_argument("--points", action="store_true", help="also draw a circle at each return")
    ap.add_argument("--point-color", default="red")
    ap.add_argument("--point-radius", type=float, default=0.15, help="[m]")
    ap.add_argument("--label", action="store_true", help="write 'lidar <ac_id>' on the polygon")
    o = ap.parse_args()
    o.a = str(o.a)
    if not 0 <= o.id <= 255:
        ap.error("--id must be 0-255")

    s = ScanShapes(o)
    ivybus.init("RplidarShape_%s" % o.a, "READY", o.b, start=False)
    ivybus.message_bind(s.ground, "FLIGHT_PARAM", s.on_flight_param)
    ivybus.message_bind(s.tm, "RPLIDAR", s.on_rplidar)
    ivybus.start()

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *a: stop.set())
    signal.signal(signal.SIGTERM, lambda *a: stop.set())
    while not stop.wait(0.5):
        s.watchdog()
    s.clear()
    time.sleep(0.3)  # let Ivy send the deletes
    ivybus.IvyStop()


if __name__ == "__main__":
    main()
