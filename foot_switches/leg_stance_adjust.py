#!/usr/bin/env python3
"""leg_stance_adjust.py -- zet de sta-stand van EEN poot hoger of lager (mm), omdat de schakelaars niet mechanisch te
verstellen zijn. Rekent de servohoeken uit en (met --go) beweegt alleen die poot in kleine stapjes daarheen.

    python3 leg_stance_adjust.py RR 9           # DRY-RUN: voet 9 mm HOGER (minder ver naar de grond); toont de hoeken
    python3 leg_stance_adjust.py RM -4          # DRY-RUN: voet 4 mm LAGER (verder naar de grond)
    python3 leg_stance_adjust.py RR 9 --go      # echt bewegen + nieuwe sta-hoek bewaren
    python3 leg_stance_adjust.py --selftest

Teken: mm > 0 = voet hoger t.o.v. het lichaam, mm < 0 = voet lager. De hoogte is t.o.v. de ORIGINELE sta-hoek (bewaard in
.foot_contact_base_<poot>.orig.json), dus herhaald gebruik stapelt niet. Begrensd op +-12 mm.
De hoeken zijn hele graden (servo-resolutie), dus de bereikte hoogte wijkt tot ~1,5 mm af; die wordt getoond.
"""
import argparse
import json
import os
import sys
import time

from contact_analysis import foot_z, LEG_SERVOS

MAX_MM = 12.0
LIFT_F, LIFT_T = -15.0, 10.0          # zelfde richting als de bewezen optiltest: femur -15, tibia +10 = ~42 mm omhoog
ROOT = "/home/pi"


def angles_for(base, mm):
    """base = [coxa, femur, tibia] (originele sta-hoek). -> (nieuwe hoeken, bereikte mm). Zoekt langs de optil-richting en
    kiest de hele-graden-combinatie die het dichtst bij mm ligt (femur/tibia niet verder dan nodig uit elkaar)."""
    c, f, t = base
    z0 = foot_z(f, t)
    best = None
    for df in range(-8, 9):
        for dt in range(-8, 9):
            # blijf dicht bij de optil-richting: dt ~ -(10/15) * df
            off_line = abs(dt - (LIFT_T / LIFT_F) * df)
            if off_line > 1.0:
                continue
            got = foot_z(f + df, t + dt) - z0
            score = (abs(got - mm), off_line, abs(df) + abs(dt))
            if best is None or score < best[0]:
                best = (score, [c, f + df, t + dt], got)
    return best[1], best[2]


def orig_base(leg):
    """Originele sta-hoek (eenmalig vastgelegd voor de eerste aanpassing)."""
    orig = f"{ROOT}/.foot_contact_base_{leg}.orig.json"
    cur = f"{ROOT}/.foot_contact_base_{leg}.json"
    if os.path.exists(orig):
        with open(orig) as fh:
            return json.load(fh)
    with open(cur) as fh:
        b = json.load(fh)
    with open(orig, "w") as fh:
        json.dump(b, fh)
    return b


def selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    base = [0, -36, -19]
    a0, g0 = angles_for(base, 0.0)
    check("1 0 mm = originele hoeken", a0 == base and abs(g0) < 1e-9)
    for mm in (9.0, 5.0, -4.0, -8.0, 12.0):
        a, got = angles_for(base, mm)
        check(f"2 {mm:+.0f} mm -> {a} bereikt {got:+.1f} mm (afwijking < 1,5 mm, juiste teken)", abs(got - mm) <= 1.5 and got * mm > 0)
        check(f"3 {mm:+.0f} mm blijft binnen de sta-grenzen van foot_contact_test (femur -45..-25, tibia -30..-10)",
              -45 <= a[1] <= -25 and -30 <= a[2] <= -10 and a[0] == 0)
    a_up, _ = angles_for(base, 9.0)
    a_dn, _ = angles_for(base, -4.0)
    check("4 hoger = femur negatiever (omhoog), lager = femur minder negatief", a_up[1] < base[1] < a_dn[1])
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("leg", nargs="?", choices=list(LEG_SERVOS))
    ap.add_argument("mm", nargs="?", type=float)
    ap.add_argument("--go", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if args.leg is None or args.mm is None:
        ap.error("geef een poot en een aantal mm")
    if abs(args.mm) > MAX_MM:
        print(f"FOUT: |mm| mag hoogstens {MAX_MM:.0f} zijn")
        return 2
    base = orig_base(args.leg)
    new, got = angles_for(base, args.mm)
    print(f"{args.leg}: originele sta-hoek {base} -> nieuwe {new}  (gevraagd {args.mm:+.1f} mm, bereikt {got:+.1f} mm)")
    if not args.go:
        print("DRY-RUN: niets bewogen.")
        return 0
    import foot_contact_test as fct
    ids = LEG_SERVOS[args.leg]
    st = fct._rpc("robot.state")
    cur = [st["servos"][str(i)] for i in ids]
    epoch = st["safety"]["stop_epoch"]
    if any(abs(cur[k] - base[k]) > 14 for k in range(3)):
        print(f"FOUT: huidige hoeken {cur} liggen ver van de sta-hoek: niet bewegen")
        return 1
    for step in range(1, 7):
        a = [round(cur[j] + (new[j] - cur[j]) * step / 6) for j in range(3)]
        if fct._rpc("robot.state")["safety"]["stop_epoch"] != epoch:
            print("stop-opdracht: afgebroken")
            return 2
        fct._op("move_leg", leg=args.leg, angles=a, runtime_ms=250)
        time.sleep(0.3)
    for _ in range(5):
        fct._op("move_leg", leg=args.leg, angles=new, runtime_ms=200)
        time.sleep(0.3)
    time.sleep(1.0)
    after = [fct._rpc("robot.state")["servos"][str(i)] for i in ids]
    print(f"{args.leg} nu: {after} (doel {new})")
    if any(abs(after[k] - new[k]) > 3 for k in range(3)):
        print("FOUT: poot staat niet op het doel; sta-hoek NIET bewaard")
        return 1
    with open(f"{ROOT}/.foot_contact_base_{args.leg}.json", "w") as fh:
        json.dump(new, fh)
    print(f"nieuwe sta-hoek bewaard voor {args.leg}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
