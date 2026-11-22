#!/usr/bin/env python3
"""leg_pin_lift_map.py -- welke GPIO-schakelaar hoort bij welke linkerpoot? Tilt LF, LM, LR een voor een op.

Per poot: pinnen lezen op sta-hoogte, poot optillen (zelfde veilige delta als foot_contact_*: femur -15, tibia +10),
vasthouden en de pinnen blijven volgen, poot terug naar de bewaarde sta-hoek. De pin die tijdens het optillen van
0 naar 1 gaat (schakelaar komt los) is die van de opgetilde poot. Pinnen die naar 0 gaan zijn buurpoten die door
de gewichtsverschuiving zwaarder belast worden: die tellen NIET mee. Niets wordt aangenomen: geen "bekende pinnen".

    python3 leg_pin_lift_map.py                  # DRY-RUN: leest alleen de pinnen, beweegt niets
    python3 leg_pin_lift_map.py --go             # echt: LF, dan LM, dan LR
    python3 leg_pin_lift_map.py --go --legs LM   # een deel
    python3 leg_pin_lift_map.py --selftest       # offline logictest

Veiligheid: hergebruikt foot_contact_test.FootContactTest (stop_epoch-afbreking, deadman-keepalive, bewaarde sta-hoek
met max. 6 graad afwijking, rustig terug aan het eind, ook bij fout/Ctrl-C).
"""
import argparse
import sys
import time

PINS = [13, 19, 26]
LEGS = {"LF": (16, 17, 18), "LM": (13, 14, 15), "LR": (10, 11, 12)}
HOLD_S = 2.5


def classify(s0, top, during=None):
    """s0/top = {pin: 0|1} op sta-hoogte en bovenaan; during = lijst met {pin: waarde}-metingen tijdens het optillen.
    -> (own_pin of None, reden, buurpinnen die dichtgingen). own_pin alleen bij precies EEN pin die van 0 naar 1 ging."""
    opened = [p for p in s0 if s0[p] == 0 and top[p] == 1]
    for sample in during or []:                       # ook kortstondig losgekomen telt (daarna weer dicht = stuiter/gewicht)
        for p in s0:
            if s0[p] == 0 and sample.get(p) == 1 and p not in opened and top.get(p) == 1:
                opened.append(p)
    closed = [p for p in s0 if s0[p] == 1 and top[p] == 0]
    if len(opened) == 1:
        return opened[0], "eenduidig: 0->1 bij optillen", closed
    if not opened:
        return None, "geen enkele pin kwam los (schakelaar sloot op sta-hoogte al niet: alleen onder belasting?)", closed
    return None, f"meerdere pinnen kwamen los {opened}: niet eenduidig", closed


def selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    check("1 een pin 0->1: eenduidig", classify({13: 0, 19: 0, 26: 0}, {13: 1, 19: 0, 26: 0})[:2] == (13, "eenduidig: 0->1 bij optillen"))
    own, why, closed = classify({13: 0, 19: 1, 26: 0}, {13: 1, 19: 0, 26: 0})
    check("2 buurpin die dichtging (1->0) telt niet mee als eigen pin", own == 13 and closed == [19])
    own, why, _ = classify({13: 1, 19: 1, 26: 1}, {13: 1, 19: 1, 26: 1})
    check("3 niets veranderd -> geen pin, met uitleg", own is None and "geen enkele pin" in why)
    own, why, _ = classify({13: 0, 19: 0, 26: 1}, {13: 1, 19: 1, 26: 1})
    check("4 twee pinnen komen los -> niet eenduidig", own is None and "niet eenduidig" in why)
    own, _, _ = classify({13: 0, 19: 0, 26: 0}, {13: 0, 19: 1, 26: 0}, during=[{13: 0, 19: 1, 26: 0}])
    check("5 pin die al bij het meten bovenaan open is", own == 19)
    own, why, _ = classify({13: 0, 19: 0, 26: 0}, {13: 0, 19: 1, 26: 0}, during=[{13: 1, 19: 1, 26: 0}])
    check("6 pin die kort losging maar bovenaan weer dicht is telt niet mee: eigen pin blijft 19", own == 19)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--go", action="store_true", help="echt bewegen (default: dry-run)")
    ap.add_argument("--legs", nargs="+", default=["LF", "LM", "LR"], choices=list(LEGS))
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()

    import foot_contact_test as fct
    import foot_contact_legs as fcl
    import json

    read_all, close = fcl.make_reader(PINS)
    result = {}
    try:
        s = read_all(PINS)
        print("Pinnen nu (1 = los, 0 = ingedrukt): " + "  ".join(f"GPIO{p}={s[p]}" for p in PINS))
        if not args.go:
            print("DRY-RUN: niets bewogen. Met --go (na akkoord) worden de poten een voor een opgetild.")
            return 0
        for leg in args.legs:
            fct.LEG, fct.SERVOS = leg, LEGS[leg]
            t = fct.FootContactTest(send=lambda a, rt, leg=leg: fct._op("move_leg", leg=leg, angles=list(a), runtime_ms=rt),
                                    read_pin=lambda: 1, get_state=lambda: fct._rpc("robot.state"))
            print(f"\n=== {leg} gaat nu OMHOOG (servo {LEGS[leg]}), blijft {HOLD_S:.1f} s boven, dan terug ===", flush=True)
            try:
                saved = None
                try:
                    with open(fcl.base_path(leg)) as fh:
                        saved = json.load(fh)
                except FileNotFoundError:
                    pass
                base, up = t.prepare(saved)
                if saved is None:
                    with open(fcl.base_path(leg), "w") as fh:
                        json.dump(base, fh)
                s0 = read_all(PINS)
                print(f"{leg}: sta-hoek {base}, optil-doel {up}; pinnen voor: " + "  ".join(f"GPIO{p}={s0[p]}" for p in PINS))
                t._move(t.up, fct.LIFT_RUNTIME_MS)
                during, t_end = [], time.monotonic() + fct.LIFT_RUNTIME_MS / 1000 + HOLD_S
                while time.monotonic() < t_end:
                    t._wait(0.1)
                    during.append(read_all(PINS))
                top = read_all(PINS)
                print(f"{leg}: pinnen bovenaan: " + "  ".join(f"GPIO{p}={top[p]}" for p in PINS))
                result[leg] = classify(s0, top, during)
            finally:
                if getattr(t, "base", None) is not None:
                    try:
                        t.restore()
                        print(f"{leg}: terug op sta-hoek")
                    except Exception as exc:
                        print(f"{leg}: terugzetten mislukt: {exc}")
            time.sleep(1.5)
    except fct.StopRequested as exc:
        print(f"AFGEBROKEN: {exc}")
    finally:
        close()
    print("\n=== uitkomst ===")
    for leg, (own, why, closed) in result.items():
        print(f"{leg}: " + (f"GPIO{own}" if own is not None else "NIET eenduidig") + f"  ({why})"
              + (f"; buurpinnen die dichtgingen: {['GPIO%d' % p for p in closed]}" if closed else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
