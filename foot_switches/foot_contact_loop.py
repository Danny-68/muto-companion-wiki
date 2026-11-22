#!/usr/bin/env python3
"""foot_contact_loop.py -- LF-poot beweegt N keer langzaam op en neer; jij plaatst voorwerpen
met verschillende diktes onder de voet (21 nov 2026).

Per cyclus: poot omhoog (korte pauze zodat je een voorwerp kunt neerleggen) -> langzaam in
stapjes omlaag -> zodra de schakelaar (GPIO16, active-low) iets raakt stopt de poot DIRECT op
die hoogte (het commando wordt vervangen door de gemeten hoek, dus er wordt niet verder
geduwd), houdt even vast en gaat weer omhoog. Er wordt niets ingetypt.

Per cyclus wordt de hoogte van het voorwerp geschat uit de gemeten servohoeken (Yahboom-
geometrie) en in /home/pi/foot_contact_loop.csv gelogd.

Veiligheid: niet verder omlaag dan de sta-hoek + 1 stap; bewaarde originele sta-hoek wordt
bewaakt; deadman-keepalive; stop_epoch-afbreking; staat de schakelaar bovenaan dicht (iets
drukt ertegenaan), dan wacht de poot tot hij vrij is (max 20 s). Houd je vingers uit de buurt
van de voet tijdens het zakken (servo's zijn sterk).

  python3 /home/pi/foot_contact_loop.py                 # 10 cycli
  python3 /home/pi/foot_contact_loop.py --cycles 3 --period 0.35
"""
import argparse
import csv
import json
import time

import foot_contact_test as fct
import foot_contact_series as fcs

CSV_PATH = "/home/pi/foot_contact_loop.csv"
RELEASE_TIMEOUT_S = 20.0


def wait_released(t, timeout_s=RELEASE_TIMEOUT_S, log=print):
    """Bovenaan: wacht (met keepalive) tot de schakelaar los is."""
    if t.read_pin() != 0:
        return
    log("  schakelaar is dicht terwijl de poot omhoog staat -- wacht tot hij los is...")
    end = t.clock() + timeout_s
    while t.read_pin() == 0:
        if t.clock() > end:
            raise RuntimeError("schakelaar bleef dicht terwijl de poot omhoog is -- gestopt")
        t._wait(0.2)


def run_cycle(t, base, top_pause_s, hold_s, log=print):
    """Poot staat omhoog. Wacht, zakt tot contact, stopt op die hoogte, houdt vast, gaat omhoog."""
    t._wait(top_pause_s)
    wait_released(t, log=log)
    res = t.lower_until_contact()
    measured = None
    est = None
    if res["contact"]:
        # NU stoppen: vervang het doel door de werkelijk gemeten stand, zodat de poot niet verder drukt
        measured = t._state()[0]
        t._move(measured, 80)
        t._wait(hold_s)
        measured = t._state()[0]
        est = round(fcs.foot_z(measured) - fcs.foot_z(base), 1)
    else:
        t._wait(0.5)
    t._move(t.up, fct.LIFT_RUNTIME_MS)
    t._wait(fct.LIFT_RUNTIME_MS / 1000 + 0.3)
    return {"contact": res["contact"], "step": res["step"], "cmd_angles": res["angles"],
            "measured_angles": measured, "est_height_mm": est}


def run_loop(t, cycles, top_pause_s, hold_s, writer=None, log=print, on_cycle_start=None):
    saved = None
    try:
        with open(fct.BASE_FILE) as fh:
            saved = json.load(fh)
    except FileNotFoundError:
        pass
    base, up = t.prepare(saved)
    log(f"Sta-hoek {base}, optil-doel {up}; voet gaat ca. {fcs.lift_height_mm(base, up):.0f} mm omhoog.")
    t.lift()
    rows = []
    for i in range(1, cycles + 1):
        if on_cycle_start:
            on_cycle_start(i)
        log(f"--- cyclus {i}/{cycles} ---")
        row = run_cycle(t, base, top_pause_s, hold_s, log=log)
        row["cycle"] = i
        rows.append(row)
        if writer:
            writer(row)
        if row["contact"]:
            log(f"  GERAAKT bij stap {row['step']}/{fct.STEP_COUNT}: voorwerp ca. {row['est_height_mm']} mm hoog, "
                f"poot stopte op {row['measured_angles']}")
        else:
            log("  niets geraakt tot de sta-hoek (geen voorwerp, of schakelaar niet bereikt)")
    return rows


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cycles", type=int, default=10)
    ap.add_argument("--period", type=float, default=0.25, help="seconden per stapje (15 stapjes omlaag)")
    ap.add_argument("--top-pause", type=float, default=3.0, help="pauze bovenaan om iets neer te leggen")
    ap.add_argument("--hold", type=float, default=3.0, help="vasthouden na contact")
    ap.add_argument("--csv", default=CSV_PATH)
    args = ap.parse_args(argv)

    # langzamer dan de standaardtest: een stap duurt de hele periode (vloeiende beweging)
    fct.STEP_PERIOD_S = args.period
    fct.STEP_RUNTIME_MS = int(args.period * 1000)

    read_pin, close_pin = fct.make_pin_reader()
    t = fct.FootContactTest(
        send=lambda a, rt: fct._op("move_leg", leg=fct.LEG, angles=list(a), runtime_ms=rt),
        read_pin=read_pin, get_state=lambda: fct._rpc("robot.state"))
    new_file = False
    try:
        open(args.csv).close()
    except FileNotFoundError:
        new_file = True
    fh = open(args.csv, "a", newline="")
    cw = csv.writer(fh)
    if new_file:
        cw.writerow(["tijd", "cyclus", "geraakt", "stap", "gem_femur", "gem_tibia", "geschat_mm"])

    def writer(r):
        m = r["measured_angles"] or [None, None, None]
        cw.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), r["cycle"], int(r["contact"]), r["step"], m[1], m[2],
                     r["est_height_mm"]])
        fh.flush()

    aborted, rows = False, []
    try:
        print(f"De poot gaat nu omhoog en beweegt {args.cycles}x langzaam op en neer. "
              f"Leg voorwerpen onder de voet tijdens de pauze bovenaan.")
        rows = run_loop(t, args.cycles, args.top_pause, args.hold, writer)
    except fct.StopRequested as exc:
        aborted = True
        print(f"AFGEBROKEN: {exc} -- mutod heeft de benen al neergezet.")
    except KeyboardInterrupt:
        print("\nCtrl-C -- poot gaat terug.")
    except RuntimeError as exc:
        print(f"FOUT: {exc}")
    finally:
        if not aborted and t.base is not None:
            print("Haal alle voorwerpen onder de voet weg: de poot zakt over 5 s terug naar de sta-hoek...")
            try:
                t._wait(5.0)
            except Exception:
                pass
            t.restore()
            print("Terug in sta-hoek.")
        fh.close()
        close_pin()
    if rows:
        print("\ncyclus  geraakt  stap  geschat(mm)")
        for r in rows:
            print(f"{r['cycle']:6}  {str(r['contact']):7}  {r['step']:4}  {r['est_height_mm']}")
        print(f"\nCSV: {args.csv}")


if __name__ == "__main__":
    import sys
    main(sys.argv[1:])
