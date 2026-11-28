#!/usr/bin/env python3
"""leg_tilt_check.py -- kijktest: houd EEN poot (stilstaand) even in een stand met meer/minder scheenbeen-helling bij gelijke
voethoogte, zodat je kunt zien welke stand de voet vlak op de grond zet. Daarna terug naar de sta-stand.

    python3 leg_tilt_check.py LM 4            # DRY-RUN: toont de hoeken
    python3 leg_tilt_check.py LM 4 --go --hold 20
    python3 leg_tilt_check.py --selftest

Helling > 0 = scheenbeen helt verder naar buiten (de buitenrand van de voet gaat omhoog). Begrensd op +-10 graden. Tijdens het
vasthouden wordt het commando herhaald (anders zet de mutod-deadman na 0,6 s de standaardstand terug).
"""
import argparse
import sys
import time

from contact_analysis import foot_z, LEG_SERVOS

BASE = [0, -36, -19]
MAX_DEG = 10


def tilt_angles(base, deg):
    """-> (nieuwe [coxa, femur, tibia], hoogteverschil mm). Lean = -femur + tibia; kies de femur die de voethoogte het best houdt."""
    c, f, t = base
    lean = -f + t + deg
    z0 = foot_z(f, t)
    best = min(range(f - 20, f + 21), key=lambda nf: (abs(foot_z(nf, lean + nf) - z0), abs(nf - f)))
    nt = lean + best
    return [c, best, nt], foot_z(best, nt) - z0


def selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    for deg in (-4, 0, 4, 8, 10):
        a, dz = tilt_angles(BASE, deg)
        lean = -a[1] + a[2] - (-BASE[1] + BASE[2])
        check(f"1 {deg:+d} graden -> {a}: helling {lean:+d}, hoogteverschil {dz:+.1f} mm (< 1,5)", lean == deg and abs(dz) < 1.5)
        check(f"2 {deg:+d} graden binnen veilige hoeken", -55 <= a[1] <= -15 and -35 <= a[2] <= 5 and a[0] == 0)
    check("3 0 graden = sta-stand", tilt_angles(BASE, 0)[0] == BASE)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("leg", nargs="?", choices=list(LEG_SERVOS))
    ap.add_argument("deg", nargs="?", type=int)
    ap.add_argument("--go", action="store_true")
    ap.add_argument("--hold", type=float, default=20.0)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if args.leg is None or args.deg is None:
        ap.error("geef een poot en een helling in graden")
    if abs(args.deg) > MAX_DEG:
        print(f"FOUT: hoogstens {MAX_DEG} graden")
        return 2
    new, dz = tilt_angles(BASE, args.deg)
    print(f"{args.leg}: sta-stand {BASE} -> {new} (helling {args.deg:+d} graden, hoogteverschil {dz:+.1f} mm)")
    if not args.go:
        print("DRY-RUN: niets bewogen.")
        return 0
    import foot_contact_test as fct
    ids = LEG_SERVOS[args.leg]
    st = fct._rpc("robot.state")
    cur = [st["servos"][str(i)] for i in ids]
    epoch = st["safety"]["stop_epoch"]
    if any(abs(cur[k] - BASE[k]) > 6 for k in range(3)):
        print(f"FOUT: {args.leg} staat niet in de sta-stand ({cur}): niet bewegen")
        return 1

    def ramp(a, b):
        for s in range(1, 7):
            if fct._rpc("robot.state")["safety"]["stop_epoch"] != epoch:
                raise SystemExit("stop-opdracht: afgebroken")
            fct._op("move_leg", leg=args.leg, angles=[round(a[j] + (b[j] - a[j]) * s / 6) for j in range(3)], runtime_ms=250)
            time.sleep(0.3)
    try:
        ramp(cur, new)
        t_end = time.monotonic() + args.hold
        while time.monotonic() < t_end:
            if fct._rpc("robot.state")["safety"]["stop_epoch"] != epoch:
                raise SystemExit("stop-opdracht: afgebroken")
            fct._op("move_leg", leg=args.leg, angles=new, runtime_ms=200)
            time.sleep(0.3)
        print(f"gemeten tijdens vasthouden: {[fct._rpc('robot.state')['servos'][str(i)] for i in ids]}")
    finally:
        ramp(new, BASE)
        time.sleep(1.0)
        print(f"terug op sta-stand: {[fct._rpc('robot.state')['servos'][str(i)] for i in ids]}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
