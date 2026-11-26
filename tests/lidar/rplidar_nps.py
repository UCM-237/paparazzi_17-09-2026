#!/usr/bin/python3
"""End-to-end test of the RPLIDAR module in the NPS simulator.

Starts, on a private Ivy bus, the NPS simulator of an aircraft with the
lidar_rplidar module and the Data Link (link.py -udp), and checks the RPLIDAR
telemetry that reaches the ground:

 - the driver scans (status SCANNING, ~10 Hz, ~500 points per revolution,
   no sync errors, no restarts);
 - every sector agrees with distances computed here, independently of the C
   code, from the world file and the rover pose;
 - the ground agent rplidar_shape.py (with the server) publishes the scan as
   a SHAPE polygon for PprzGCS, with its vertices where the pose and the
   sector distances put them, and deletes it when it exits.

The pose: position from ROTORCRAFT_FP (exact in NPS with NPS_BYPASS_INS);
heading from --heading (the NPS rover FDM starts facing east, 90 deg), because
the attitude in the rover telemetry is not reliable in NPS. Without RC the
simulated rover stays at its start position; the test checks that it does.

Build the nps target first (Paparazzi Center or
make -f Makefile.ac AIRCRAFT=Rover_Lidar nps.compile), then:

  tests/lidar/rplidar_nps.py [-a Rover_Lidar] [--world conf/simulator/rplidar/ucm_test.xml] [-t 20]
"""

import argparse
import math
import os
import re
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

HOME = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
os.environ["PAPARAZZI_HOME"] = HOME
os.environ["PAPARAZZI_SRC"] = HOME
sys.path.insert(0, os.path.join(HOME, "sw", "lib", "python"))
from pprzground import ivybus  # noqa: E402,F401  (fixes of ivy-python races)
from ivy.std_api import IvyInit, IvyStart, IvyBindMsg, IvyStop  # noqa: E402

POS_COEF = 1. / 256    # ROTORCRAFT_FP east/north, INT32_POS_FRAC
STATUS = ["INIT", "STOPPING", "WAIT_SCAN", "SCANNING"]


def load_world(path):
    """Circles (x, y, r) and segments (x1, y1, x2, y2), ENU metres"""
    circles, segments = [], []
    for e in ET.parse(path).getroot():
        if e.tag == "circle":
            circles.append(tuple(float(e.get(k)) for k in ("x", "y", "r")))
        elif e.tag == "segment":
            segments.append(tuple(float(e.get(k)) for k in ("x1", "y1", "x2", "y2")))
        elif e.tag == "polygon":
            pts = [(float(p.get("x")), float(p.get("y"))) for p in e.findall("point")]
            pairs = list(zip(pts, pts[1:]))
            if e.get("closed", "true").lower() not in ("false", "0") and len(pts) > 2:
                pairs.append((pts[-1], pts[0]))
            segments += [(a[0], a[1], b[0], b[1]) for a, b in pairs]
    return circles, segments


def cast(world, ox, oy, ux, uy):
    """Distance to the nearest obstacle along the ray, or None"""
    best = None
    for cx, cy, r in world[0]:
        fx, fy = ox - cx, oy - cy
        b = fx * ux + fy * uy
        disc = b * b - (fx * fx + fy * fy - r * r)
        if disc >= 0:
            s = math.sqrt(disc)
            t = -b - s if -b - s >= 0 else -b + s
            if t >= 0 and (best is None or t < best):
                best = t
    for x1, y1, x2, y2 in world[1]:
        ex, ey = x2 - x1, y2 - y1
        den = ux * ey - uy * ex
        if abs(den) < 1e-12:
            continue
        wx, wy = x1 - ox, y1 - oy
        t = (wx * ey - wy * ex) / den
        s = (wx * uy - wy * ux) / den
        if t >= 0 and 0 <= s <= 1 and (best is None or t < best):
            best = t
    return best


def sector_truth(world, east, north, psi, i, n, max_range=12.0):
    """Distances [m] of the rays of sector i (None = no return), 0.1 deg apart"""
    w = 360. / n
    out = []
    for k in range(int(w * 10)):
        a = math.radians(i * w - w / 2 + k * 0.1) + psi
        d = cast(world, east, north, math.sin(a), math.cos(a))
        out.append(d if d is not None and 0.05 <= d <= max_range else None)
    return out


class Bus:
    def __init__(self, bus):
        self.msgs = []
        self.lock = threading.Lock()
        IvyInit("rplidartest", "READY", 0, lambda *a: None, lambda *a: None)
        IvyStart(bus)
        IvyBindMsg(self.on, "^(.*)$")

    def on(self, agent, text):
        with self.lock:
            self.msgs.append((time.time(), text))

    def find(self, rx):
        r = re.compile(rx)
        with self.lock:
            return [(ts, t) for (ts, t) in self.msgs if r.search(t)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-a", default="Rover_Lidar")
    ap.add_argument("--world", default="conf/simulator/rplidar/ucm_test.xml",
                    help="world file, also given to the simulator (RPLIDAR_SIM_WORLD)")
    ap.add_argument("-t", type=float, default=20., help="seconds of simulation")
    ap.add_argument("--port", type=int, default=2778)
    ap.add_argument("--tol", type=float, default=0.15, help="distance tolerance [m]")
    ap.add_argument("--heading", type=float, default=90., help="rover heading [deg] (NPS rover start: 90 = east)")
    a = ap.parse_args()

    ac_id = None
    for e in ET.parse(os.path.join(HOME, "conf", "conf.xml")).getroot():
        if e.get("name") == a.a:
            ac_id = e.get("ac_id")
    if ac_id is None:
        sys.exit("aircraft %s not in conf/conf.xml" % a.a)
    world_path = a.world if os.path.isabs(a.world) else os.path.join(HOME, a.world)
    world = load_world(world_path)
    bus_addr = "127.255.255.255:%d" % a.port
    bus = Bus(bus_addr)
    procs, logs = [], {}
    env = dict(os.environ, RPLIDAR_SIM_WORLD=world_path)

    def start(name, args):
        f = open("/tmp/rplidartest_%s_%d.log" % (name, os.getpid()), "w")
        logs[name] = f.name
        procs.append(subprocess.Popen(args, stdout=f, stderr=subprocess.STDOUT, cwd=HOME, env=env))

    ok = True

    def check(label, cond, detail=""):
        nonlocal ok
        print("%-58s %s %s" % (label, "OK  " if cond else "FAIL", detail))
        ok = ok and bool(cond)

    try:
        start("link", ["/usr/bin/python3", HOME + "/sw/ground_segment/tmtc/link.py", "-b", bus_addr, "-udp", "-udp_broadcast"])
        start("server", ["/usr/bin/python3", HOME + "/sw/ground_segment/tmtc/server.py", "-b", bus_addr, "-n"])
        start("shape", ["/usr/bin/python3", HOME + "/sw/ground_segment/tmtc/rplidar_shape.py", "-a", ac_id, "-b", bus_addr, "--id", "200"])
        time.sleep(2)
        start("sim", ["/usr/bin/python3", HOME + "/sw/simulator/pprzsim-launch", "-a", a.a, "-t", "nps",
                      "-b", bus_addr, "--norc", "--nodisplay"])
        time.sleep(a.t)

        lid = bus.find(r"^\d+ RPLIDAR ")
        fp = bus.find(r"^\d+ ROTORCRAFT_FP ")
        check("RPLIDAR messages received", len(lid) >= a.t, "%d in %.0f s" % (len(lid), a.t))
        if not lid or not fp:
            raise RuntimeError("no RPLIDAR or ROTORCRAFT_FP telemetry")
        sim_log = open(logs["sim"]).read()
        check("simulator loaded the world file", "RPLIDAR sim: %d circles and %d segments" % (len(world[0]), len(world[1])) in sim_log,
              os.path.relpath(world_path, HOME))

        last = lid[-1][1].split()
        status, freq, npts, revs, sync, restarts = int(last[2]), float(last[3]), int(last[4]), int(last[5]), int(last[6]), int(last[7])
        check("status SCANNING", status == 3, STATUS[status] if status < 4 else str(status))
        check("revolution frequency ~10 Hz", abs(freq - 10) < 0.5, "%.2f Hz" % freq)
        check("points with a return per revolution (C1: <= ~500)", 0 < npts <= 520, str(npts))
        check("revolutions keep coming", revs >= 10 * (a.t - 5), "%d" % revs)
        check("no sync errors, no restarts", sync == 0 and restarts == 0, "sync=%d restarts=%d" % (sync, restarts))

        # geometry: each sector against the truth at the rover pose
        pos = [(int(t.split()[2]) * POS_COEF, int(t.split()[3]) * POS_COEF) for _, t in fp]
        moved = max(math.hypot(e - pos[0][0], n - pos[0][1]) for e, n in pos)
        check("rover stays at its start position", moved < 0.05, "moved %.2f m" % moved)
        psi = math.radians(a.heading)
        tested = bad = hits = 0
        worst = ""
        for ts, text in lid[len(lid) // 3:]:  # skip the start
            f = text.split()
            if int(f[2]) != 3:
                continue
            dist = [int(x) / 1000. for x in f[8].split(",")]
            n = len(dist)
            g = min(fp, key=lambda m: abs(m[0] - ts))[1].split()
            east, north = int(g[2]) * POS_COEF, int(g[3]) * POS_COEF
            for i, d in enumerate(dist):
                rays = sector_truth(world, east, north, psi, i, n)
                hit = [r for r in rays if r is not None]
                tested += 1
                if d == 0:
                    good = len(hit) < len(rays)  # some rays of the sector see nothing
                else:
                    hits += 1
                    good = bool(hit) and min(hit) - a.tol <= d <= max(hit) + a.tol
                if not good:
                    bad += 1
                    worst = "sector %d: got %.2f m, truth %s at E=%.2f N=%.2f psi=%.0f deg" % (
                        i, d, "none" if not hit else "%.2f..%.2f" % (min(hit), max(hit)), east, north, math.degrees(psi))
        check("sectors agree with the world geometry", tested > 0 and bad <= tested // 200,
              "%d sectors (%d with a return), %d wrong %s" % (tested, hits, bad, worst))
        check("the lidar sees obstacles", hits > 0)

        # SHAPE polygon for PprzGCS
        shapes = bus.find(r"^ground SHAPE 200 ")
        check("rplidar_shape.py publishes the scan polygon (SHAPE)", len(shapes) >= a.t / 2 - 4, "%d messages" % len(shapes))
        if shapes:
            f = shapes[-1][1].split()
            # ground SHAPE id linecolor fillcolor opacity shape status latarr lonarr radius text
            lats = [int(x) * 1e-7 for x in f[8].split(",")]
            lons = [int(x) * 1e-7 for x in f[9].split(",")]
            fpg = bus.find(r"^ground FLIGHT_PARAM %s " % ac_id)[-1][1].split()
            lat0, lon0, hdg = float(fpg[6]), float(fpg[7]), float(fpg[5])
            dist = [int(x) / 1000. for x in bus.find(r"^\d+ RPLIDAR ")[-1][1].split()[8].split(",")]
            err = 0.
            for i, (la, lo) in enumerate(zip(lats, lons)):
                north = math.radians(la - lat0) * 6378137.
                east = math.radians(lo - lon0) * 6378137. * math.cos(math.radians(lat0))
                r = dist[i] if dist[i] > 0 else 12.
                aa = math.radians(hdg + i * 360. / len(lats))
                err = max(err, math.hypot(north - r * math.cos(aa), east - r * math.sin(aa)))
            check("polygon: one vertex per sector, shape=Polygon, status=create",
                  len(lats) == len(dist) and f[6] == "1" and f[7] == "0", "%d vertices" % len(lats))
            check("polygon vertices at pose + sector distance", err < 0.2, "max error %.3f m" % err)
        shape_proc = procs[2]
        shape_proc.terminate()
        shape_proc.wait(5)
        time.sleep(0.5)
        dels = [t for _, t in bus.find(r"^ground SHAPE 200 ") if t.split()[7] == "1"]
        check("polygon deleted when rplidar_shape.py exits", len(dels) >= 1)
    finally:
        for p in procs:
            p.terminate()
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()
        IvyStop()
    if not ok:
        print("logs: %s" % " ".join(logs.values()))
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
