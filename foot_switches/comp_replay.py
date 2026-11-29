#!/usr/bin/env python3
"""comp_replay.py -- speelt de ECHTE schakelaarstanden uit een compensatie.csv (50 Hz) opnieuw door een compensator, zonder robot.

    python3 comp_replay.py walk_runs/<run> [--module PAD_NAAR_contact_compensator.py]

De zwaaifase wordt uit het regelnummer gereconstrueerd (de driver begint op fase 0 en telt per regel 20 ms van de cyclus van 1,6 s).
Let op: dit is open-loop. Grijpt de compensator in, dan zouden de schakelaars op de echte robot daarna anders reageren.
"""
import argparse, csv, importlib.util, math, os, sys

LEGS = ['RF', 'RM', 'RR', 'LR', 'LM', 'LF']                      # poot-index 0..5
PHASE = [0.5, 0.0, 0.5, 0.0, 0.5, 0.0]                           # tripod-offsets uit phoenix_gait.py
SWITCH = {'LF': 0.7, 'LM': 2.5, 'LR': 3.3, 'RF': 0.7, 'RM': 5.0, 'RR': 12.6}     # zelfde als SWITCH_OFFSET_MM in de driver
DT, CYCLE, LIFT = 0.02, 1.6, 60.0


def replay(rows, module, search=False):
    kw = {'search': True} if search else {}
    comp = module.ContactCompensator(range(6), {i: SWITCH[n] for i, n in enumerate(LEGS)}, **kw)
    early = {n: 0 for n in LEGS}
    seen = {n: False for n in LEGS}
    for k, r in enumerate(rows):
        for i, n in enumerate(LEGS):
            ph = (k * DT / CYCLE + PHASE[i] + 1e-9) % 1.0
            t = 0.5 - 0.5 * math.cos(math.pi * ph / 0.5) if ph < 0.5 else None
            v = r[n + '_contact']
            z = math.sin(math.pi * t) * LIFT if t is not None else 0.0
            comp.adjust(i, t, (0.0, 0.0, z), 0.0, None if v == '' else bool(int(v)))
            if t is None:
                seen[n] = False
            elif comp.state[i]['early'] and not seen[n]:
                early[n] += 1
                seen[n] = True
    return comp, early


def load(path):
    spec = importlib.util.spec_from_file_location('comp_mod', path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--module', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'contact_compensator.py'))
    ap.add_argument('--search', action='store_true', help='ook het zoeken van zwevende voeten aanzetten')
    a = ap.parse_args()
    rows = list(csv.DictReader(open(os.path.join(a.run, 'compensatie.csv'))))
    comp, early = replay(rows, load(a.module), a.search)
    print(f"{len(rows)} regels, module {a.module}")
    for i, n in enumerate(LEGS):
        ev = [e for e in comp.events if e[0] == i]
        print(f"{n}: {len(ev)} landingen" + (f", geschatte hoogtes {[round(e[2] - SWITCH[n], 1) for e in ev]} mm boven de grond" if ev else "")
              + f"; zwaaien afgekeurd als 'vastzittend': {early[n]}"
              + (f"; gezocht {len(sr)}x, gezakt {[e[1] for e in sr]} mm, contact gevonden {sum(e[2] for e in sr)}x" if a.search and (
                  sr := [e for e in comp.searches if e[0] == i]) else ("; niet gezocht" if a.search else "")))
