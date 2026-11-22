#!/usr/bin/env python3
"""walk_fwd_back.py -- een stukje vooruit en daarna weer terug lopen, gemeten met odometrie, bewaakt met LiDAR.

Draait in de humble_run-container (ROS2 + localhost-TCP naar mutod). Stuurt alleen robot.move/robot.stop naar mutod.

    python3 walk_fwd_back.py --selftest              # offline logictest, geen ROS/robot
    python3 walk_fwd_back.py                         # DRY-RUN: leest LiDAR/odometrie, stuurt NIETS, toont het plan
    python3 walk_fwd_back.py --live [--dist 0.25]    # ECHT lopen (alleen na "start" van de gebruiker)

Veiligheid: loopt per etappe maximaal `dist` meter (gemeten via /odom_fused); stopt zodra de LiDAR-ruimte in de
looprichting onder MIN_CLEAR_M komt, de odometrie vastloopt of de etappe MAX_LEG_S duurt; stuurt robot.move steeds
opnieuw (deadman 0,6 s) en ALTIJD robot.stop aan het eind of bij een fout/Ctrl-C.
"""
import argparse
import json
import math
import socket
import sys
import time

MUTOD = ("127.0.0.1", 8420)
SPEED_MPS = 0.05          # onder MOVE_REFERENCE_MAX_MPS (0,06) in mutod
MIN_CLEAR_M = 0.35        # LiDAR-ruimte in looprichting waaronder gestopt wordt
START_MARGIN_M = 0.35     # voor het starten moet er dist + deze marge vrij zijn
SECTOR_DEG = 25.0         # half-opening van de voor-/achter-sector
MAX_LEG_S = 25.0
TICK_S = 0.2
ODOM_STALE_S = 1.0
STALL_S = 4.0             # zo lang geen vooruitgang (< 1 cm) = vastgelopen


def sector_clearance(ranges, angle_min, angle_inc, rmin, rmax, center_deg):
    """Kleinste geldige afstand (m) in een sector van +-SECTOR_DEG rond center_deg (base_link-conventie, 0 = voor).
    /scan_fixed heeft frame 'laser' met rotatie 0 t.o.v. base_link (muto_lidar_heading_fix_2026-09-13)."""
    best = None
    for i, r in enumerate(ranges):
        if not (r == r) or r in (float("inf"), float("-inf")) or r < rmin or r > rmax:
            continue
        a = math.degrees(angle_min + i * angle_inc)
        d = (a - center_deg + 180.0) % 360.0 - 180.0
        if abs(d) <= SECTOR_DEG:
            best = r if best is None else min(best, r)
    return best


def leg_ok_to_start(clear_m, dist):
    return clear_m is not None and clear_m >= dist + START_MARGIN_M


def progress_along(p0, yaw0, p):
    """Verplaatsing langs de beginrichting (+ = vooruit) en dwars daarop, in m."""
    dx, dy = p[0] - p0[0], p[1] - p0[1]
    return dx * math.cos(yaw0) + dy * math.sin(yaw0), -dx * math.sin(yaw0) + dy * math.cos(yaw0)


def selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    n = 360
    ranges = [3.0] * n                     # 1 graad per straal, hoek 0 = index 0 (angle_min = 0)
    inc = math.radians(1.0)
    check("1 vrije ruimte: voor 3,0 m", abs(sector_clearance(ranges, 0.0, inc, 0.05, 30.0, 0.0) - 3.0) < 1e-9)
    ranges[10] = 0.4                       # obstakel op +10 graden = binnen de voorsector
    check("2 obstakel op +10 graden telt voor voor", sector_clearance(ranges, 0.0, inc, 0.05, 30.0, 0.0) == 0.4)
    check("3 ... maar niet voor achter", sector_clearance(ranges, 0.0, inc, 0.05, 30.0, 180.0) == 3.0)
    ranges[10] = 3.0; ranges[350] = 0.5    # 350 graden = -10 graden (wikkelt rond)
    check("4 -10 graden (index 350) telt voor voor", sector_clearance(ranges, 0.0, inc, 0.05, 30.0, 0.0) == 0.5)
    ranges[350] = 3.0; ranges[180] = 0.6
    check("5 obstakel op 180 graden telt voor achter, niet voor", sector_clearance(ranges, 0.0, inc, 0.05, 30.0, 180.0) == 0.6
          and sector_clearance(ranges, 0.0, inc, 0.05, 30.0, 0.0) == 3.0)
    bad = [float("inf"), float("nan"), 0.01, 99.0] + [2.0] * 356
    check("6 inf/nan/te dichtbij/te ver worden genegeerd", sector_clearance(bad, 0.0, inc, 0.05, 30.0, 0.0) == 2.0)
    check("7 geen geldige straal -> None (en dan niet starten)", sector_clearance([float('inf')] * 360, 0.0, inc, 0.05, 30.0, 0.0) is None
          and not leg_ok_to_start(None, 0.25))
    check("8 start-eis: 0,25 m lopen vraagt >= 0,60 m vrij", leg_ok_to_start(0.60, 0.25) and not leg_ok_to_start(0.59, 0.25))
    fwd, side = progress_along((1.0, 2.0), math.pi / 2, (1.0, 2.3))   # robot kijkt naar +y, loopt 0,3 m naar +y
    check("9 voortgang langs kijkrichting (yaw 90 graden)", abs(fwd - 0.3) < 1e-9 and abs(side) < 1e-9)
    fwd, _ = progress_along((0.0, 0.0), 0.0, (-0.2, 0.0))
    check("10 achteruit geeft negatieve voortgang", abs(fwd + 0.2) < 1e-9)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


class Mutod:
    def __init__(self):
        self.s = socket.create_connection(MUTOD, timeout=3)
        self.f = self.s.makefile("rb")
        self.i = 0

    def call(self, method, params=None):
        self.i += 1
        req = {"jsonrpc": "2.0", "id": self.i, "method": method}
        if params is not None:
            req["params"] = params
        self.s.sendall((json.dumps(req) + "\n").encode())
        return json.loads(self.f.readline())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--live", action="store_true", help="stuur ECHTE robot.move-commando's (default: dry-run)")
    ap.add_argument("--backend", choices=["mutod", "cmdvel"], default="mutod",
                    help="mutod = STM32-firmware-gait via robot.move; cmdvel = Python-gait (phoenix_driver.py moet draaien)")
    ap.add_argument("--forward-only", action="store_true", help="alleen de vooruit-etappe (geen terug)")
    ap.add_argument("--log", default=None, help="CSV met tijd(unix), etappe, afgelegd, zijwaarts, ruimte per tick")
    ap.add_argument("--speed", type=float, default=SPEED_MPS, help="loopsnelheid in m/s (0,02..0,06; standaard 0,05)")
    ap.add_argument("--dist", type=float, default=0.25, help="meter per etappe (default 0,25; max 0,5)")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    dist = min(max(args.dist, 0.05), 0.5)
    speed = min(max(args.speed, 0.02), 0.06)

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node("walk_fwd_back")
    st = {"scan": None, "odom": None, "odom_t": 0.0}

    def on_scan(m):
        st["scan"] = m

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        st["odom"] = ((p.x, p.y), math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        st["odom_t"] = time.monotonic()
    node.create_subscription(LaserScan, "/scan_fixed", on_scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom_fused", on_odom, qos_profile_sensor_data)   # best-effort leest ook reliable-bronnen

    def spin(t=0.05):
        rclpy.spin_once(node, timeout_sec=t)

    def clearance(center_deg):
        m = st["scan"]
        return None if m is None else sector_clearance(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, center_deg)

    t0 = time.monotonic()
    while (st["scan"] is None or st["odom"] is None) and time.monotonic() - t0 < 8:
        spin()
    if st["scan"] is None or st["odom"] is None:
        print("FOUT: geen /scan_fixed of /odom_fused ontvangen"); return 2
    cf, cb = clearance(0.0), clearance(180.0)
    fmt = lambda v: "geen" if v is None else f"{v:.2f} m"
    print(f"LiDAR-ruimte voor: {fmt(cf)} | achter: {fmt(cb)} | nodig om te starten: {dist + START_MARGIN_M:.2f} m | etappe {dist:.2f} m")
    legs = (("VOORUIT", +1, 0.0),) if args.forward_only else (("VOORUIT", +1, 0.0), ("ACHTERUIT", -1, 180.0))
    print(f"Plan: ETAPPE 1 vooruit {dist:.2f} m (vx=+{speed:g})" + ("" if args.forward_only else f", stil, ETAPPE 2 achteruit {dist:.2f} m (vx=-{speed:g})") + ", stop.")
    if not leg_ok_to_start(cf, dist):
        print("AFGEBROKEN: te weinig ruimte VOOR de robot voor de vooruit-etappe."); return 3
    if not args.forward_only and not leg_ok_to_start(cb, dist):
        print("AFGEBROKEN: te weinig ruimte ACHTER de robot voor de achteruit-etappe."); return 3
    if not args.live:
        print("DRY-RUN: niets gestuurd. Met --live (na akkoord) loopt de robot echt.")
        return 0

    md = Mutod()
    pub = None
    if args.backend == "cmdvel":
        from geometry_msgs.msg import Twist
        pub = node.create_publisher(Twist, "cmd_vel", 10)
        time.sleep(0.5)

    def cmdvel(vx):
        m = Twist(); m.linear.x = float(vx); pub.publish(m)

    def halt(normal):
        """mutod: robot.stop. cmdvel: eerst nul-snelheid; bij een gewone stop krijgt phoenix_driver tijd voor zijn eigen
        stop-reeks (debounce + vertraging + neutraal, ca. 4 s) voor robot.stop; bij een noodstop meteen allebei."""
        if pub is not None:
            for _ in range(3):
                cmdvel(0.0); spin(0.05)
            if normal:
                t_end = time.monotonic() + 4.5
                while time.monotonic() < t_end:
                    cmdvel(0.0); spin(0.1)
        md.call("robot.stop")
    ok = True
    logf = open(args.log, "w") if args.log else None
    if logf:
        logf.write("t_unix,etappe,afgelegd_m,zijwaarts_m,ruimte_m\n")
    start_xy = st["odom"][0]
    try:
        for name, sign, center in legs:
            (p0, yaw0), t_leg, last_prog, t_prog = st["odom"], time.monotonic(), 0.0, time.monotonic()
            print(f"--- {name}: start odom ({p0[0]:.3f}, {p0[1]:.3f}) ---", flush=True)
            reason = None
            while reason is None:
                spin(0.02)
                tn = time.monotonic()
                if tn - st["odom_t"] > ODOM_STALE_S:
                    reason = "odometrie verouderd"; break
                fwd, side = progress_along(p0, yaw0, st["odom"][0])
                got = sign * fwd                      # afgelegde afstand in de gewenste richting
                c = clearance(center)
                if got >= dist:
                    reason = f"doel bereikt ({got:.3f} m)"
                elif c is None or c < MIN_CLEAR_M:
                    reason = f"ruimte in looprichting te klein ({fmt(c)})"
                elif tn - t_leg > MAX_LEG_S:
                    reason = f"tijdslimiet {MAX_LEG_S:.0f} s"
                elif abs(got - last_prog) >= 0.01:
                    last_prog, t_prog = got, tn
                elif tn - t_prog > STALL_S and tn - t_leg > STALL_S:
                    reason = f"geen vooruitgang gedurende {STALL_S:.0f} s"
                if reason:
                    break
                if pub is not None:
                    cmdvel(sign * speed)
                else:
                    r = md.call("robot.move", {"vx": sign * speed, "vy": 0.0, "vyaw": 0.0})
                    if "error" in r:
                        reason = f"mutod weigert: {r['error']}"; break
                if logf:
                    logf.write(f"{time.time():.3f},{name},{got:.4f},{side:.4f},{'' if c is None else f'{c:.3f}'}\n"); logf.flush()
                print(f"  {tn - t_leg:5.1f}s  afgelegd {got:+.3f} m  zijwaarts {side:+.3f}  ruimte {fmt(c)}", flush=True)
                end = tn + TICK_S
                while time.monotonic() < end:
                    spin(0.02)
            halt(normal=reason.startswith("doel bereikt"))
            print(f"--- {name} klaar: {reason} ---", flush=True)
            if not reason.startswith("doel bereikt"):
                ok = False
                break
            time.sleep(2.0)                           # even stilstaan voor de volgende etappe
            for _ in range(10):
                spin(0.05)
    finally:
        if logf:
            logf.close()
        try:
            if pub is not None:
                cmdvel(0.0)
            md.call("robot.stop")
        except Exception as exc:
            print("WAARSCHUWING: robot.stop mislukt:", exc)
    for _ in range(10):
        spin(0.05)
    (pe, _) = st["odom"]
    print(f"RESULTAAT: {'alle etappen gehaald' if ok else 'AFGEBROKEN (zie reden)'}; afstand eind t.o.v. begin (odom): "
          f"{math.hypot(pe[0] - start_xy[0], pe[1] - start_xy[1]):.3f} m")
    return 0 if ok else 4


if __name__ == "__main__":
    sys.exit(main())
