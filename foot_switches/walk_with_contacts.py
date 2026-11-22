#!/usr/bin/env python3
"""walk_with_contacts.py -- 50 cm vooruit lopen met tegelijk de voetcontact-schakelaars (links) loggen. Draait op de HOST.

Het lopen zelf doet walk_fwd_back.py (in de container: odometrie-afstand, LiDAR-bewaking, robot.stop aan het eind); hier
draait een logger voor GPIO13 (LF), GPIO26 (LM), GPIO19 (LR) en na afloop komt er een grafiek + samenvatting.

    python3 walk_with_contacts.py --selftest          # offline: logger met nagebootste pinnen
    python3 walk_with_contacts.py                     # DRY-RUN: leest de pinnen en doet de LiDAR-controle, stuurt niets
    python3 walk_with_contacts.py --go [--dist 0.5]   # ECHT lopen (alleen na "start" van de gebruiker)

Uitvoer in /home/pi/walk_runs/<tijd>/: events.csv (schakelaar-wissels), walk_log.csv (afstand per tick), contacten.png.
Vereist de minimale stack:  /home/pi/muto_stack_start.sh min
"""
import argparse
import csv
import json
import os
import socket
import subprocess
import sys
import threading
import time

import contact_analysis as ca

PIN_LEG = {pin: leg for leg, pin in ca.LEG_PINS.items()}
PINS = [ca.LEG_PINS["LF"], ca.LEG_PINS["LM"], ca.LEG_PINS["LR"]]
OUT_ROOT = "/home/pi/walk_runs"
SAMPLE_S = 0.004
CONTAINER_CMD = "source /opt/ros/humble/setup.bash && cd /root && python3 walk_fwd_back.py {args} 2>&1"


class PinLogger(threading.Thread):
    """Leest de pinnen elke SAMPLE_S en bewaart alleen wissels: (t_unix, pin, waarde). Eerste rij per pin = beginstand."""

    def __init__(self, read_all, pins, period=SAMPLE_S, clock=time.time, sleep=time.sleep):
        super().__init__(daemon=True)
        self.read_all, self.pins, self.period, self.clock, self.sleep = read_all, pins, period, clock, sleep
        self.events, self.error = [], None
        self._halt = threading.Event()

    def run(self):
        try:
            last = self.read_all(self.pins)
            t = self.clock()
            self.events += [(t, p, last[p]) for p in self.pins]
            while not self._halt.is_set():
                self.sleep(self.period)
                cur = self.read_all(self.pins)
                t = self.clock()
                for p in self.pins:
                    if cur[p] != last[p]:
                        self.events.append((t, p, cur[p]))
                last = cur
        except Exception as exc:          # een leesfout mag het lopen niet raken: melden, niet crashen
            self.error = exc

    def stop(self):
        self._halt.set()
        self.join(timeout=2)


def mutod_stop():
    try:
        with socket.create_connection(("127.0.0.1", 8420), timeout=2) as s:
            s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": "robot.stop"}) + "\n").encode())
            s.makefile("rb").readline()
    except OSError as exc:
        print("WAARSCHUWING: robot.stop via host mislukt:", exc)


def selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    script = [{13: 1, 26: 1, 19: 1}, {13: 1, 26: 1, 19: 1}, {13: 0, 26: 1, 19: 1}, {13: 0, 26: 0, 19: 1}, {13: 1, 26: 0, 19: 1}]
    it = iter(script)
    stop_after = len(script)
    calls = {"n": 0}

    def reader(pins):
        calls["n"] += 1
        if calls["n"] > stop_after:
            lg._halt.set()
            return script[-1]
        return next(it)
    ticks = iter(range(100))
    lg = PinLogger(reader, PINS, period=0, clock=lambda: float(next(ticks)), sleep=lambda s: None)
    lg.run()
    ev = lg.events
    check("1 eerste rijen = beginstand van alle 3 pinnen", [e[1:] for e in ev[:3]] == [(13, 1), (26, 1), (19, 1)])
    check("2 alleen wissels daarna: 13 gaat dicht, 26 gaat dicht, 13 weer los", [e[1:] for e in ev[3:]] == [(13, 0), (26, 0), (13, 1)])
    check("3 geen wissels voor pin 19", all(e[1] != 19 for e in ev[3:]))

    def broken(pins):
        raise OSError("gpio weg")
    lg2 = PinLogger(broken, PINS, period=0, sleep=lambda s: None)
    lg2.run()
    check("4 leesfout wordt bewaard in .error i.p.v. een crash", isinstance(lg2.error, OSError))
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


def run_walk_in_container(args_str, echo=True):
    p = subprocess.Popen(["docker", "exec", "humble_run", "bash", "-c", CONTAINER_CMD.format(args=args_str)],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        for line in p.stdout:
            if "[WARN]" in line:
                continue
            if echo:
                print(line.rstrip(), flush=True)
        return p.wait()
    except BaseException:
        mutod_stop()                       # bij Ctrl-C/fout: eerst de robot stoppen
        p.terminate()
        raise


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--go", action="store_true", help="echt lopen (default: dry-run)")
    ap.add_argument("--dist", type=float, default=0.5)
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()

    sys.path.insert(0, "/home/pi")
    import foot_contact_legs as fcl
    read_all, close = fcl.make_reader(PINS)
    try:
        now = read_all(PINS)
        print("Schakelaars nu (0 = ingedrukt): " + "  ".join(f"{PIN_LEG[p]}(GPIO{p})={now[p]}" for p in PINS))
        subprocess.run(["docker", "cp", "/home/pi/walk_fwd_back.py", "humble_run:/root/walk_fwd_back.py"], check=True, capture_output=True)
        if subprocess.run(["docker", "exec", "humble_run", "pgrep", "-f", "[r]f2o_laser_odometry_node"], capture_output=True).returncode != 0:
            print("FOUT: stack draait niet. Start eerst:  /home/pi/muto_stack_start.sh min")
            return 2
        base = f"--forward-only --dist {args.dist}"
        if not args.go:
            rc = run_walk_in_container(base)
            print("DRY-RUN: niets gestuurd. Met --go (na akkoord) loopt de robot echt." if rc == 0 else f"dry-run eindigde met code {rc}")
            return rc

        out = os.path.join(OUT_ROOT, time.strftime("%Y%m%d_%H%M%S"))
        os.makedirs(out, exist_ok=True)
        logger = PinLogger(read_all, PINS)
        logger.start()
        time.sleep(0.5)
        t_cmd = time.time()
        rc = run_walk_in_container(f"--live {base} --log /tmp/walk_log.csv")
        time.sleep(0.5)
        logger.stop()
        subprocess.run(["docker", "cp", "humble_run:/tmp/walk_log.csv", os.path.join(out, "walk_log.csv")], capture_output=True)
    finally:
        close()
    if logger.error:
        print("WAARSCHUWING: schakelaar-logger stopte met een fout:", logger.error)
    with open(os.path.join(out, "events.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t_unix", "pin", "waarde"])
        w.writerows(logger.events)

    rows = []
    try:
        with open(os.path.join(out, "walk_log.csv")) as fh:
            rows = [(float(r["t_unix"]), float(r["afgelegd_m"])) for r in csv.DictReader(fh)]
    except (OSError, ValueError, KeyError):
        pass
    if not rows:
        print(f"Geen looplog; wel de schakelaar-events in {out}")
        return rc or 3
    t0, t1 = rows[0][0], rows[-1][0] + 0.5
    ev = {}
    for t, pin, v in logger.events:
        ev.setdefault(pin, []).append((t, v))
    iv = {leg: ca.contact_intervals(ev.get(pin, []), t0, t1) for leg, pin in ca.LEG_PINS.items()}
    print(f"\n=== schakelaars tijdens de loop ({t1 - t0:.1f} s, {rows[-1][1]:.2f} m afgelegd) ===")
    print(f"{'poot':5s} {'GPIO':>5s} {'contact':>8s} {'tikken':>7s} {'gem.duur':>9s} {'periode':>8s}  wissels")
    for leg, pin in ca.LEG_PINS.items():
        s = ca.summarize(iv[leg], t0, t1)
        n_ev = sum(1 for t, v in ev.get(pin, [])[1:] if t0 <= t <= t1)
        f = lambda v, u: "-" if v is None else f"{v:.2f}{u}"
        print(f"{leg:5s} {pin:5d} {s['contact_pct']:7.0f}% {s['touchdowns']:7d} {f(s['mean_contact_s'], ' s'):>9s} {f(s['mean_period_s'], ' s'):>8s}  {n_ev}")
    if iv["LF"] and iv["LR"]:
        print(f"LF en LR tegelijk dicht: {ca.overlap_pct(iv['LF'], iv['LR'], t0, t1):.0f}% van de tijd; "
              f"LF en LM: {ca.overlap_pct(iv['LF'], iv['LM'], t0, t1):.0f}%")
    png = ca.draw_png(os.path.join(out, "contacten.png"), iv, t0 - 0.5, t1, progress=rows,
                      title=f"Voetcontact tijdens {args.dist:.2f} m lopen (gevuld = dicht = voet belast)")
    print(f"\nGrafiek: {png}\nData:    {out}")
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
