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
PINS = list(ca.LEG_PINS.values())            # alle zes (contact_analysis.LEG_PINS)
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


class TelemetryLogger(threading.Thread):
    """Vraagt robot.state op (eigen verbinding) en bewaart (t_unix, 18 hoeken) zodra de hoeken veranderen. Let op: mutod leest
    de servo's tijdens bewegen maar ~2 Hz uit, dus dit zijn weinig metingen per seconde."""

    def __init__(self, period=0.05):
        super().__init__(daemon=True)
        self.period, self.samples, self.error = period, [], None
        self._halt = threading.Event()

    def run(self):
        try:
            s = socket.create_connection(("127.0.0.1", 8420), timeout=2)
            f, last, i = s.makefile("rb"), None, 0
            while not self._halt.is_set():
                i += 1
                s.sendall((json.dumps({"jsonrpc": "2.0", "id": i, "method": "robot.state"}) + "\n").encode())
                st = json.loads(f.readline()).get("result") or {}
                sv = st.get("servos")
                if sv:
                    ang = tuple(sv[str(k)] for k in range(1, 19))
                    if ang != last:
                        self.samples.append((time.time(), list(ang)))
                        last = ang
                time.sleep(self.period)
        except Exception as exc:
            self.error = exc

    def stop(self):
        self._halt.set()
        self.join(timeout=2)


def start_contactd(log_path):
    """Start contactd (host) en wacht tot hij geldige standen geeft. -> (proc, read_all, close). read_all(pins) geeft {pin: 0|1}
    zoals de GPIO (0 = ingedrukt)."""
    proc = subprocess.Popen([sys.executable, "/home/pi/contactd.py", "--log", log_path], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    s = None
    for _ in range(40):
        time.sleep(0.25)
        if proc.poll() is not None:
            raise RuntimeError("contactd stopte meteen: " + (proc.stdout.read() or "")[-400:])
        try:
            s = socket.create_connection(("127.0.0.1", 8421), timeout=1.0)
            break
        except OSError:
            continue
    if s is None:
        proc.terminate()
        raise RuntimeError("contactd bereikbaar maken lukte niet")
    f = s.makefile("rb")

    def read_all(pins):
        s.sendall(b"get\n")
        r = json.loads(f.readline())
        if "error" in r:
            raise RuntimeError("contactd: " + r["error"])
        return {ca.LEG_PINS[leg]: (0 if r[leg] else 1) for leg in ca.LEG_PINS}

    def close():
        try:
            s.close()
        except OSError:
            pass
        proc.terminate()
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            proc.kill()
    time.sleep(0.3)
    return proc, read_all, close


DRIVER_SRC = ("source /opt/ros/humble/setup.bash && source /root/yahboomcar_ros2_ws/software/library_ws_humble/install/setup.bash"
              " && source /root/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash")


def start_phoenix_driver(lift_mm, compensate=False, search=False, hold=False, level=False, imu=False):
    for f in ("phoenix_driver.py", "phoenix_gait.py", "mutod_client.py", "contact_compensator.py", "stance_holder.py", "imu_leveler.py"):
        subprocess.run(["docker", "cp", f"/home/pi/{f}", f"humble_run:/root/{f}"], check=True, capture_output=True)
    subprocess.run(["docker", "exec", "humble_run", "pkill", "-f", "[p]hoenix_driver.py"], capture_output=True)
    subprocess.run(["docker", "exec", "humble_run", "rm", "-rf", "/tmp/phoenix_driver.log", "/tmp/phoenix_logs"], capture_output=True)   # geen oud log laten meetellen
    env = f"PHOENIX_LIFT_MM={lift_mm:g} PHOENIX_LOG_DIR=/tmp/phoenix_logs" + (" PHOENIX_CONTACT=1" if compensate else "") + (" PHOENIX_SEARCH=1" if search else "") + (" PHOENIX_HOLD=1" if hold else "") + (" PHOENIX_LEVEL=1" if level else "") + (" PHOENIX_IMU_LOG=1" if imu else "")
    time.sleep(1.0)
    subprocess.run(["docker", "exec", "-d", "humble_run", "bash", "-c",
                    f"{DRIVER_SRC} && cd /root && {env} exec python3 phoenix_driver.py > /tmp/phoenix_driver.log 2>&1"],
                   check=True, capture_output=True)
    for _ in range(40):
        time.sleep(0.5)
        log = subprocess.run(["docker", "exec", "humble_run", "cat", "/tmp/phoenix_driver.log"], capture_output=True, text=True).stdout
        if "Phoenix driver gestart" in log:      # log is hierboven gewist, dus dit is DEZE start; de neutrale stand is dan al klaar
            time.sleep(2.0)
            lift_line = [l.split("]: ", 1)[-1] for l in log.splitlines() if "lift_height" in l]
            print(f"phoenix_driver draait ({lift_line[0] if lift_line else 'lift 40 mm (standaard)'})")
            if not lift_line and abs(lift_mm - 40.0) > 1e-9:
                print("FOUT: gevraagde lift is niet aangekomen bij de driver"); return False
            if compensate and "contact-compensatie AAN" not in log:
                print("FOUT: contact-compensatie is niet aangezet in de driver; log:\n" + log[-500:]); return False
            if compensate:
                print("contact-compensatie AAN in de driver (alle zes poten)")
            if search and "zoeken van zwevende voeten AAN" not in log:
                print("FOUT: zoeken is niet aangezet in de driver; log:\n" + log[-500:]); return False
            if search:
                print("zoeken van zwevende voeten AAN in de driver")
            if hold and "sta-stand vasthouden AAN" not in log:
                print("FOUT: vasthouden is niet aangezet in de driver; log:\n" + log[-500:]); return False
            if hold:
                print("sta-stand vasthouden AAN in de driver")
            if level and "IMU-waterpas AAN" not in log:
                print("FOUT: waterpas is niet aangezet in de driver; log:\n" + log[-500:]); return False
            if level:
                print("IMU-waterpas AAN in de driver")
            return True
    print("FOUT: phoenix_driver startte niet; log:\n" + log[-600:])
    return False


def stop_phoenix_driver():
    subprocess.run(["docker", "exec", "humble_run", "pkill", "-f", "[p]hoenix_driver.py"], capture_output=True)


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
    st = lambda **kw: {**{p: 1 for p in PINS}, **{ca.LEG_PINS[k]: v for k, v in kw.items()}}
    script = [st(), st(), st(LF=0), st(LF=0, RR=0), st(RR=0)]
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
    lf, rr, n = ca.LEG_PINS["LF"], ca.LEG_PINS["RR"], len(PINS)
    check("1 eerste rijen = beginstand van alle zes pinnen", n == 6 and [e[1:] for e in ev[:n]] == [(p, 1) for p in PINS])
    check("2 alleen wissels daarna: LF dicht, RR dicht, LF weer los", [e[1:] for e in ev[n:]] == [(lf, 0), (rr, 0), (lf, 1)])
    check("3 geen wissels voor de andere vier pinnen", all(e[1] in (lf, rr) for e in ev[n:]))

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
    ap.add_argument("--speed", type=float, default=0.05, help="loopsnelheid m/s (standaard 0,05; gemeten ~7,5 cm/s bij 0,05 firmware)")
    ap.add_argument("--gait", choices=["firmware", "phoenix"], default="firmware",
                    help="firmware = STM32-gait (robot.move); phoenix = Python-gait met instelbare --lift")
    ap.add_argument("--lift", type=float, default=40.0, help="voethoogte in mm voor --gait phoenix (20..70, standaard 40)")
    ap.add_argument("--compensate", action="store_true",
                    help="alleen met --gait phoenix: alle zes poten stoppen met zakken zodra hun schakelaar sluit (contactd + driver)")
    ap.add_argument("--search", action="store_true",
                    help="alleen met --compensate: een voet zonder contact in de stand zakt rustig tot de schakelaar sluit (max 15 mm)")
    ap.add_argument("--hold", action="store_true",
                    help="alleen met --gait phoenix: de driver houdt de sta-stand vast zolang hij stilstaat (tot een stopopdracht)")
    ap.add_argument("--imu", action="store_true", help="alleen met --gait phoenix: IMU 15x per seconde loggen (imu_snel.csv)")
    ap.add_argument("--level", action="store_true",
                    help="alleen met --gait phoenix en --hold: lichaam waterpas houden met de IMU (zet --imu ook aan)")
    args = ap.parse_args(argv)
    args.imu = args.imu or args.level
    if args.selftest:
        return selftest()

    sys.path.insert(0, "/home/pi")
    import foot_contact_legs as fcl
    if args.compensate and args.gait != "phoenix":
        print("FOUT: --compensate werkt alleen met --gait phoenix")
        return 2
    if args.hold and args.gait != "phoenix":
        print("FOUT: --hold werkt alleen met --gait phoenix")
        return 2
    if args.imu and args.gait != "phoenix":
        print("FOUT: --imu en --level werken alleen met --gait phoenix")
        return 2
    if args.level and not args.hold:
        print("FOUT: --level werkt alleen samen met --hold (anders staat de beginstand scheef)")
        return 2
    if args.search and not args.compensate:
        print("FOUT: --search werkt alleen samen met --compensate")
        return 2
    tag = "firmware" if args.gait == "firmware" else f"phoenix{args.lift:g}" + ("comp" if args.compensate else "") + ("zoek" if args.search else "") + ("vast" if args.hold else "") + ("pas" if args.level else "")
    out = os.path.join(OUT_ROOT, time.strftime("%Y%m%d_%H%M%S") + "_" + tag)
    if args.go:
        os.makedirs(out, exist_ok=True)
    if args.compensate:      # contactd claimt de pinnen en logt de wissels zelf; de gait vraagt de standen daar op
        cd_proc, read_all, close = start_contactd(os.path.join(out, "events.csv") if args.go else "/tmp/contactd_dry.csv")
    else:
        read_all, close = fcl.make_reader(PINS)
    logger = None
    try:
        now = read_all(PINS)
        print("Schakelaars nu (0 = ingedrukt): " + "  ".join(f"{PIN_LEG[p]}(GPIO{p})={now[p]}" for p in PINS))
        subprocess.run(["docker", "cp", "/home/pi/walk_fwd_back.py", "humble_run:/root/walk_fwd_back.py"], check=True, capture_output=True)
        if subprocess.run(["docker", "exec", "humble_run", "pgrep", "-f", "[r]f2o_laser_odometry_node"], capture_output=True).returncode != 0:
            print("FOUT: stack draait niet. Start eerst:  /home/pi/muto_stack_start.sh min")
            return 2
        base = f"--forward-only --dist {args.dist} --speed {args.speed}" + (" --backend cmdvel" if args.gait == "phoenix" else "")
        if not args.go:
            rc = run_walk_in_container(base)
            print("DRY-RUN: niets gestuurd. Met --go (na akkoord) loopt de robot echt." if rc == 0 else f"dry-run eindigde met code {rc}")
            return rc

        if args.gait == "phoenix" and not start_phoenix_driver(args.lift, args.compensate, args.search, args.hold, args.level, args.imu):
            stop_phoenix_driver()
            return 4
        tele = TelemetryLogger()
        if not args.compensate:
            logger = PinLogger(read_all, PINS)
            logger.start()
        tele.start()
        time.sleep(1.0)
        subprocess.run(["docker", "exec", "humble_run", "rm", "-f", "/tmp/walk_log.csv"], capture_output=True)   # geen oude log hergebruiken
        t_cmd = time.time()
        try:
            rc = run_walk_in_container(f"--live {base} --log /tmp/walk_log.csv")
        finally:
            if args.gait == "phoenix":
                stop_phoenix_driver()
        time.sleep(0.5)
        if logger is not None:
            logger.stop()
        tele.stop()
        subprocess.run(["docker", "cp", "humble_run:/tmp/walk_log.csv", os.path.join(out, "walk_log.csv")], capture_output=True)
        if args.gait == "phoenix":      # kanteling altijd (ook zonder compensatie, anders is er niets te vergelijken)
            for name in ("kanteling.csv",) + (("compensatie.csv",) if args.compensate else ()) + (("imu_snel.csv",) if args.imu else ()):
                subprocess.run(["docker", "cp", f"humble_run:/tmp/phoenix_logs/{name}", os.path.join(out, name)], capture_output=True)
    finally:
        close()
    if args.compensate:      # contactd is nu gestopt en heeft events.csv weggeschreven
        evs = ca.read_events(os.path.join(out, "events.csv"))
        class _L:
            error = None
            events = sorted((t, pin, v) for pin, lst in evs.items() for t, v in lst)
        logger = _L()
    elif logger.error:
        print("WAARSCHUWING: schakelaar-logger stopte met een fout:", logger.error)
    if not args.compensate:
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
    if not rows or rc != 0:
        print(f"\nGEEN GELDIGE LOOP (afgebroken of geen looplog, code {rc}): geen analyse. Ruwe schakelaar-events staan in {out}")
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
    print("\n=== afwijkingen in het ritme per poot (voetzetting vroeger/later dan normaal, stuiteren) ===")
    any_an = False
    for leg in ca.LEG_PINS:
        an = ca.anomalies(iv[leg])
        if an["median_period"] is None:
            print(f"{leg}: te weinig voetzettingen om het ritme te beoordelen"); continue
        parts = [f"VROEG {t - t0:.1f} s (periode {per:.2f} s, {dev:+.2f})" for t, per, dev in an["early"]]
        parts += [f"LAAT {t - t0:.1f} s (periode {per:.2f} s, {dev:+.2f})" for t, per, dev in an["late"]]
        parts += [f"STUITER {t - t0:.1f} s (gat {g:.2f} s)" for t, g in an["bounce"]]
        any_an |= bool(parts)
        print(f"{leg}: mediane periode {an['median_period']:.2f} s; " + ("; ".join(parts) if parts else "geen afwijkingen"))
    if not any_an:
        print("Geen enkele poot week af van zijn ritme.")
    same, other = ca.tripod_overlap(iv, t0, t1)
    if same is not None and other is not None:
        print(f"Tripod-patroon: gemiddeld {same:.0f}% tegelijk dicht binnen een groep (LF+LR+RM / RF+RR+LM), {other:.0f}% tussen de groepen.")
    lift = ca.lift_from_telemetry(tele.samples, t_cmd, t0, t1)
    print(f"\n=== voethoogte uit servohoeken ({args.gait}{'' if args.gait == 'firmware' else f', ingesteld {args.lift:g} mm'}) ===")
    print("(mutod leest de servo's tijdens het lopen ~2x per seconde: de piek is een ondergrens)")
    print(f"{'poot':9s} {'metingen':>9s} {'piek':>8s} {'p90':>8s} {'piek-tot-piek':>14s}")
    for leg, r in lift.items():
        fm = lambda v: "-" if v is None else f"{v:.0f} mm"
        if r.get("invalid"):
            print(f"{leg:9s} ONGELDIG: {r['invalid']}")
            continue
        print(f"{leg:9s} {r['n_walk']:9d} {fm(r['peak_mm']):>8s} {fm(r['p90_mm']):>8s} {fm(r['p2p_mm']):>14s}")
    with open(os.path.join(out, "telemetrie.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t_unix"] + [f"servo{k}" for k in range(1, 19)])
        w.writerows([[f"{t:.3f}"] + a for t, a in tele.samples])
    att_series = None
    try:
        att_rows = ca.read_rows(os.path.join(out, "kanteling.csv"))
        at = ca.attitude_summary(att_rows, t_cmd, t0, t1)
        if at:
            print(f"\n=== kanteling van het lichaam (STM32, ~2 metingen per s; {at['n']} tijdens het lopen) ===")
            print(f"begin: roll {at['roll_ref']:+.1f} graden, pitch {at['pitch_ref']:+.1f} graden")
            print(f"grootste afwijking: roll {at['roll_dev']:+.1f} graden (op {at['roll_t']:.1f} s), pitch {at['pitch_dev']:+.1f} graden (op {at['pitch_t']:.1f} s); "
                  f"bereik roll {at['roll_range']:.1f}, pitch {at['pitch_range']:.1f} graden")
            att_series = [(float(r["t_unix"]), float(r["roll_deg"]) - at["roll_ref"], float(r["pitch_deg"]) - at["pitch_ref"]) for r in att_rows]
    except (OSError, KeyError, ValueError):
        pass
    if args.compensate:
        try:
            cs = ca.comp_summary(ca.read_rows(os.path.join(out, "compensatie.csv")), t0, t1)
            print("\n=== contact-compensatie (poot stopt met zakken bij contact) ===")
            for leg, r in cs.items():
                st = "-" if r["stale_pct"] is None else f"{r['stale_pct']:.0f}%"
                zk = f"; {r['searches']}x gezocht, diepste {r['search_max_mm']:.0f} mm" if args.search and r.get("searches") is not None else ""
                print(f"{leg}: {r['landings']} landingen, grootste vastgehouden hoogte {r['hold_max_mm']:.0f} mm, {st} van de tijd zonder verse contactgegevens (open-loop){zk}")
        except (OSError, KeyError, ValueError):
            print("WAARSCHUWING: geen compensatie-log van de driver gevonden")
    png = ca.draw_png(os.path.join(out, "contacten.png"), iv, t0 - 0.5, t1, progress=rows, attitude=att_series,
                      title=f"Voetcontact tijdens {args.dist:.2f} m lopen (gevuld = dicht = voet belast)")
    print(f"\nGrafiek: {png}\nData:    {out}")
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
