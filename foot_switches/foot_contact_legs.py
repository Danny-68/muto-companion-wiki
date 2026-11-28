#!/usr/bin/env python3
"""foot_contact_legs.py -- voetcontact-test per poot, met automatische pin-herkenning (22 nov 2026).

Voor LF/LM/LR (of een deel daarvan): poot omhoog -> langzaam in stapjes omlaag -> stopt zodra een
schakelaar sluit -> houdt vast -> omhoog. De pin die sluit hoort bij die poot (de user heeft
alleen LF=GPIO16 opgegeven; de rest wordt hier gevonden, niet aangenomen).

Pin-logica per cyclus:
  - snapshot op sta-hoogte (S0) en bovenaan (T);
  - pinnen die bovenaan al dicht zijn (0) horen bij ANDERE poten (of zijn defect) en worden niet
    meegenomen; de overige pinnen worden gevolgd tijdens het zakken;
  - de pin die sluit (en bovenaan open was) is de pin van deze poot. Sluit er niets, of meer dan
    een, dan wordt dat gemeld en niets aangenomen;
  - pinnen die tijdens het optillen van 0 naar 1 gingen zijn een tweede aanwijzing.

Veiligheid: identiek aan foot_contact_loop.py (langzaam, stop op contact met vervanging door de
gemeten hoek, niet voorbij sta-hoek+1 stap, bewaarde sta-hoek per poot met max. 6 graad afwijking,
deadman-keepalive, stop_epoch-afbreking, poot rustig terug aan het eind).
"""
import argparse
import csv
import json
import os
import time
from collections import Counter

import foot_contact_test as fct
import foot_contact_series as fcs

LEGS = {"LF": (16, 17, 18), "LM": (13, 14, 15), "LR": (10, 11, 12),
        "RF": (1, 2, 3), "RM": (4, 5, 6), "RR": (7, 8, 9)}      # zelfde nummering als mutod/protocol.LEG_SERVO_IDS
KNOWN_PINS = {"LF": 13, "LM": 26, "LR": 19,   # links: 22 nov 2026 (optillen/handdruk/gait)
              "RF": 16, "RM": 21, "RR": 20}   # rechts: 28 nov 2026 gemeten met optillen EN zakken (fysieke pinnen 36/40/38)
# 22 nov 2026: user gaf op: GND op pin 39, schakelaars op GPIO26, 19, 13 (poot-toewijzing
# onbekend: wordt per poot gevonden). Oude pinnen blijven alleen via --pins beschikbaar.
DEFAULT_PINS = [13, 26, 19, 16, 21, 20]
# 28 nov 2026: user gaf op: de drie rechter schakelaars op de FYSIEKE pinnen 36, 38 en 40 = GPIO16, 20 en 21
# (poot-toewijzing onbekend: wordt per poot gevonden).
CANDIDATES = [16, 17, 27, 22, 23, 24, 25, 26, 19, 13, 20, 21]
CSV_PATH = "/home/pi/foot_contact_legs.csv"


def base_path(leg):
    return f"/home/pi/.foot_contact_base_{leg}.json"


def run_leg(t, leg, read_all, cycles, top_pause_s, hold_s, base_file=None, log=print, known_pin=None,
            candidates=CANDIDATES, writer=None):
    """t is een FootContactTest; fct.LEG/fct.SERVOS moeten al op deze poot staan."""
    base_file = base_file or base_path(leg)
    saved = None
    try:
        with open(base_file) as fh:
            saved = json.load(fh)
    except FileNotFoundError:
        pass
    base, up = t.prepare(saved)
    if saved is None:
        with open(base_file, "w") as fh:
            json.dump(base, fh)
        log(f"{leg}: eerste keer, sta-hoek {base} bewaard in {base_file}")
    log(f"{leg}: sta-hoek {base} ({'bewaard' if saved else 'gemeten'}), optil-doel {up}")

    S0 = read_all(candidates)
    log(f"{leg}: pinnen op sta-hoogte: {fmt(S0)}")
    t._move(t.up, fct.LIFT_RUNTIME_MS)
    t._wait(fct.LIFT_RUNTIME_MS / 1000 + 0.4)
    T = read_all(candidates)
    changed_on_lift = [p for p in candidates if S0[p] == 0 and T[p] == 1]
    log(f"{leg}: pinnen bovenaan:      {fmt(T)}" + (f"   (0->1 bij optillen: {changed_on_lift})" if changed_on_lift else ""))

    results = []
    for cyc in range(1, cycles + 1):
        t._wait(top_pause_s)
        T = read_all(candidates)
        closed_top = [p for p in candidates if T[p] == 0]
        # Eigen pin = de pin die bij het optillen van 0 naar 1 ging (buurpoten kunnen door
        # gewichtsverschuiving dichtgaan en mogen NIET als contact van deze poot tellen).
        own = known_pin if known_pin is not None else (changed_on_lift[0] if len(changed_on_lift) == 1 else None)
        if own is not None:
            monitored = [own] if T[own] == 1 else []
        else:
            monitored = [p for p in candidates if T[p] == 1]   # geen bewijs: alle open pinnen, onzeker
        if not monitored:
            log(f"  cyclus {cyc}: geen pin om te volgen (bovenaan al dicht: {closed_top}) -- overgeslagen")
            results.append({"cycle": cyc, "contact": False, "pins": [], "step": None, "est": None})
            continue
        t.read_pin = lambda mon=tuple(monitored): min(read_all(list(mon)).values())
        res = t.lower_until_contact()
        pins, measured, est = [], None, None
        if res["contact"]:
            measured = t._state()[0]
            t._move(measured, 80)                      # NU stoppen op de gemeten stand
            now = read_all(candidates)
            pins = [p for p in monitored if now[p] == 0]
            t._wait(hold_s)
            measured = t._state()[0]
            est = round(fcs.foot_z(measured) - fcs.foot_z(base), 1)
        else:
            t._wait(0.5)
        t._move(t.up, fct.LIFT_RUNTIME_MS)
        t._wait(fct.LIFT_RUNTIME_MS / 1000 + 0.3)
        row = {"cycle": cyc, "contact": res["contact"], "pins": pins, "step": res["step"], "est": est,
               "measured": measured}
        results.append(row)
        if writer:
            writer(leg, row)
        if res["contact"]:
            log(f"  cyclus {cyc}: CONTACT bij stap {res['step']}/{fct.STEP_COUNT} op pin(nen) "
                f"{['GPIO%d' % p for p in pins]}, hoogte ca. {est} mm")
        else:
            log(f"  cyclus {cyc}: GEEN contact tot de sta-hoek (gevolgde pinnen: {['GPIO%d' % p for p in monitored]}"
                + (f"; eigen pin {own}" if own is not None else "; geen eigen pin bekend") + ")")

    seen = [tuple(r["pins"]) for r in results if r["contact"]]
    verdict = None
    if seen:
        c = Counter(seen)
        (best, n), = c.most_common(1)
        if len(best) == 1 and n == len(seen):
            verdict = best[0]
    own_pin = changed_on_lift[0] if len(changed_on_lift) == 1 else None
    return {"leg": leg, "pin": verdict if verdict is not None else None, "own_pin": own_pin,
            "results": results, "changed_on_lift": changed_on_lift, "base": base}


def fmt(d):
    return " ".join(f"GPIO{p}={v}" for p, v in d.items())


def make_reader(pins):
    import gpiod
    chip = gpiod.Chip(fct.GPIO_CHIP)
    lines = {}
    for p in pins:
        l = chip.get_line(p)
        l.request(consumer="foot_legs", type=gpiod.LINE_REQ_DIR_IN, flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)
        lines[p] = l

    def read_all(pins):
        return {p: lines[p].get_value() for p in pins}

    def close():
        for l in lines.values():
            l.release()
        chip.close()
    time.sleep(0.05)
    return read_all, close


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--legs", nargs="+", default=["LF", "LM", "LR"], choices=list(LEGS))
    ap.add_argument("--cycles", type=int, default=2)
    ap.add_argument("--period", type=float, default=0.25)
    ap.add_argument("--top-pause", type=float, default=2.0)
    ap.add_argument("--hold", type=float, default=2.0)
    ap.add_argument("--csv", default=CSV_PATH)
    ap.add_argument("--pins", nargs="+", type=int, default=DEFAULT_PINS, help="te volgen GPIO-pinnen")
    ap.add_argument("--known-pins", action="store_true", help="gebruik alleen de bekende pin per poot (KNOWN_PINS)")
    args = ap.parse_args(argv)

    fct.STEP_PERIOD_S = args.period
    fct.STEP_RUNTIME_MS = int(args.period * 1000)
    read_all, close = make_reader(args.pins)
    new_file = not os.path.exists(args.csv)
    fh = open(args.csv, "a", newline="")
    cw = csv.writer(fh)
    if new_file:
        cw.writerow(["tijd", "poot", "cyclus", "contact", "pinnen", "stap", "gem_femur", "gem_tibia", "geschat_mm"])

    def writer(leg, r):
        m = r.get("measured") or [None, None, None]
        cw.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), leg, r["cycle"], int(r["contact"]),
                     "+".join(f"GPIO{p}" for p in r["pins"]), r["step"], m[1], m[2], r["est"]])
        fh.flush()

    summary = []
    t = None
    aborted = False
    try:
        for leg in args.legs:
            fct.LEG, fct.SERVOS = leg, LEGS[leg]
            t = fct.FootContactTest(
                send=lambda a, rt, leg=leg: fct._op("move_leg", leg=leg, angles=list(a), runtime_ms=rt),
                read_pin=lambda: 1, get_state=lambda: fct._rpc("robot.state"))
            print(f"\n=== {leg}: de poot gaat nu omhoog en beweegt {args.cycles}x langzaam omlaag/omhoog ===")
            try:
                summary.append(run_leg(t, leg, read_all, args.cycles, args.top_pause, args.hold,
                                       known_pin=KNOWN_PINS.get(leg) if args.known_pins else None,
                                       candidates=args.pins, writer=writer))
            finally:
                if t.base is not None and not aborted:
                    print(f"{leg}: terug naar sta-hoek...")
                    try:
                        t.restore()
                    except Exception as exc:
                        print(f"{leg}: terugzetten mislukt: {exc}")
            time.sleep(1.0)
    except fct.StopRequested as exc:
        aborted = True
        print(f"AFGEBROKEN: {exc} -- mutod heeft de benen al neergezet.")
    except KeyboardInterrupt:
        print("\nCtrl-C -- poot gaat terug.")
    except RuntimeError as exc:
        print(f"FOUT: {exc}")
    finally:
        fh.close()
        close()
    print("\n=== samenvatting ===")
    for s in summary:
        got = [r for r in s["results"] if r["contact"]]
        pin = (f"GPIO{s['pin']}" if s["pin"] is not None
               else (f"GPIO{s['own_pin']} (alleen uit optillen: komt los)" if s["own_pin"] is not None
                     else "NIET eenduidig gevonden"))
        print(f"{s['leg']}: pin {pin}; {len(got)}/{len(s['results'])} cycli met contact"
              + (f"; hoogtes {[r['est'] for r in got]} mm" if got else "")
              + (f"; 0->1 bij optillen: {s['changed_on_lift']}" if s["changed_on_lift"] else ""))


if __name__ == "__main__":
    import sys
    main(sys.argv[1:])
