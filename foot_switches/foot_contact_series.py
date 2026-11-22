#!/usr/bin/env python3
"""foot_contact_series.py -- reeks voetcontact-proeven met verschillende diktes (21 nov 2026).

Per proef: poot omhoog (blijft omhoog), JIJ legt een blok onder de voet en typt de
dikte in mm + Enter, dan zakt de poot in stapjes tot de schakelaar sluit, houdt even
vast, en gaat weer omhoog voor de volgende proef. Na de laatste proef (of bij leeg
antwoord / Ctrl-C) gaat de poot rustig terug naar de bewaarde sta-hoek.

Elke proef komt in een CSV: ingevoerde dikte, contactstap, commando- en gemeten
hoeken en de uit de Yahboom-geometrie berekende voethoogte (schatting).

Tijdens het wachten op jouw invoer stuurt een achtergronddraad de huidige doelhoek
opnieuw, zodat de mutod-deadman (0.6 s) de poot niet ongevraagd neerzet.

Gebruik (in een terminal, jij typt de diktes):
  python3 /home/pi/foot_contact_series.py             # 10 proeven
  python3 /home/pi/foot_contact_series.py --trials 5
"""
import argparse
import csv
import json
import math
import threading
import time

import foot_contact_test as fct

# Yahboom-kinematica (kinematicLib.py ik2Angle): afstanden in mm
L2, L3 = 72.6, 134.5
CSV_PATH = "/home/pi/foot_contact_series.csv"
SAFETY_MARGIN_MM = 5.0


def foot_z(raw):
    """Verticale voetpositie (mm, ten opzichte van het femur-gewricht) uit RAW servohoeken
    [coxa, femur, tibia]. raw = [ik_coxa, -ik_femur, ik_tibia] (zie leg.py)."""
    F = math.radians(-raw[1])
    T = math.radians(raw[2])
    return L2 * math.sin(F) + L3 * math.sin(F + T - math.pi / 2)


def lift_height_mm(base, up):
    return foot_z(up) - foot_z(base)


class KeepAlive:
    """Stuurt tijdens blokkerende invoer elke 0.3 s de huidige doelhoek opnieuw."""

    def __init__(self, t):
        self.t, self._stop = t, threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self._stop.wait(fct.KEEPALIVE_S):
            try:
                self.t._move(self.t.current, 100)
            except Exception:
                pass

    def __enter__(self):
        self._th.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        self._th.join(timeout=1.0)


def real_ask(t):
    def ask(prompt):
        with KeepAlive(t):
            try:
                return input(prompt)
            except EOFError:
                return ""
    return ask


def run_trial(t, base, thickness_mm, hold_s=1.5):
    """Poot staat omhoog. Zakt tot contact, houdt vast, meet, gaat weer omhoog."""
    res = t.lower_until_contact()
    measured = None
    if res["contact"]:
        t._wait(0.5)
        measured = t._state()[0]
        t._wait(max(0.0, hold_s - 0.5))
    else:
        t._wait(0.5)
    t._move(t.up, fct.LIFT_RUNTIME_MS)
    t._wait(fct.LIFT_RUNTIME_MS / 1000 + 0.3)
    est = None
    if measured is not None:
        est = round(foot_z(measured) - foot_z(base), 1)
    return {"thickness_mm": thickness_mm, "contact": res["contact"], "step": res["step"],
            "cmd_angles": res["angles"], "measured_angles": measured, "est_height_mm": est}


def run_series(t, ask, trials, writer=None, log=print):
    saved = None
    try:
        with open(fct.BASE_FILE) as fh:
            saved = json.load(fh)
    except FileNotFoundError:
        pass
    base, up = t.prepare(saved)
    max_mm = lift_height_mm(base, up) - SAFETY_MARGIN_MM
    log(f"Sta-hoek {base}, optil-doel {up}; voet gaat ca. {lift_height_mm(base, up):.0f} mm omhoog "
        f"-> blokken tot ~{max_mm:.0f} mm passen.")
    t.lift()
    rows = []
    for i in range(1, trials + 1):
        while True:
            raw = ask(f"\nProef {i}/{trials}: leg het blok onder de voet, typ de dikte in mm + Enter "
                      f"(0 = zonder blok, leeg = stoppen): ").strip().replace(",", ".")
            if raw == "":
                return rows
            try:
                mm = float(raw)
            except ValueError:
                log("  geen getal, probeer opnieuw")
                continue
            if mm < 0 or mm > max_mm:
                log(f"  {mm} mm past niet (max ~{max_mm:.0f} mm); kies een dunner blok")
                continue
            break
        row = run_trial(t, base, mm)
        row["trial"] = i
        rows.append(row)
        if writer:
            writer(row)
        if row["contact"]:
            log(f"  CONTACT bij stap {row['step']}/{fct.STEP_COUNT}, geschatte hoogte "
                f"{row['est_height_mm']} mm (ingevoerd {mm} mm)")
        else:
            log(f"  GEEN contact tot stap {row['step']} -- blok te dun of schakelaar niet bereikt")
    return rows


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--csv", default=CSV_PATH)
    args = ap.parse_args(argv)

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
        cw.writerow(["tijd", "proef", "dikte_mm", "contact", "stap", "cmd_femur", "cmd_tibia",
                     "gem_femur", "gem_tibia", "geschat_mm"])

    def writer(r):
        m = r["measured_angles"] or [None, None, None]
        cw.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), r["trial"], r["thickness_mm"], int(r["contact"]),
                     r["step"], r["cmd_angles"][1], r["cmd_angles"][2], m[1], m[2], r["est_height_mm"]])
        fh.flush()

    aborted = False
    rows = []
    try:
        print("De poot gaat nu omhoog.")
        rows = run_series(t, real_ask(t), args.trials, writer)
    except fct.StopRequested as exc:
        aborted = True
        print(f"AFGEBROKEN: {exc} -- mutod heeft de benen al neergezet.")
    except KeyboardInterrupt:
        print("\nCtrl-C -- poot gaat terug.")
    except RuntimeError as exc:
        print(f"FOUT: {exc}")
    finally:
        if not aborted and t.base is not None:
            print("Poot rustig terug naar de bewaarde sta-hoek...")
            t.restore()
        fh.close()
        close_pin()
    if rows:
        print("\ndikte(mm)  contact  stap  geschat(mm)")
        for r in rows:
            print(f"{r['thickness_mm']:8.1f}  {str(r['contact']):7}  {r['step']:4}  {r['est_height_mm']}")
        print(f"\nCSV: {args.csv}")


if __name__ == "__main__":
    import sys
    main(sys.argv[1:])
