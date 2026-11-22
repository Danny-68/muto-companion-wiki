#!/usr/bin/env python3
"""phoenix_contact_selftest.py -- offline (in de container: MutoLib nodig voor phoenix_gait): de hele gait met contact-compensatie
tegen een nagebouwd terrein. Geen robot, geen GPIO.

    docker cp ... ; docker exec humble_run bash -c 'cd /root && python3 phoenix_contact_selftest.py'
"""
import io, contextlib, math, sys
sys.path.insert(0, "/root"); sys.path.insert(0, "/home/pi/muto/MutoLib/MutoLib"); sys.path.insert(0, "/home/pi")
from phoenix_gait import PhoenixGait, GAITS, NEUTRAL_POS
from contact_compensator import ContactCompensator
from MutoLib import Servo, Leg, point3d

fails = 0
def check(name, cond):
    global fails
    print(f"[{'OK  ' if cond else 'FAIL'}] {name}"); fails += 0 if cond else 1

HZ, CYCLE = 50, 1.6
LEFT = (3, 4, 5)
def run(book_mm=None, book_cycle=1, comp=True, lift=60.0, contacts_on=True, cycles=4):
    gait = GAITS["tripod"]; gait.lift_height = lift
    eng = PhoenixGait()
    if comp: eng.comp = ContactCompensator(LEFT)
    prev = None; out = []
    n = int(cycles * CYCLE * HZ)
    for k in range(n):
        phase = (k / HZ / CYCLE) % 1.0
        cyc = int(k / HZ / CYCLE)
        ct = None
        if contacts_on:
            ct = {}
            for leg in LEFT:
                zoff = None if prev is None else prev[leg][2] - NEUTRAL_POS[leg][2]
                lp = (phase + GAITS['tripod'].leg_offsets[leg]) % 1.0          # fase van DEZE poot (zwaai = eerste helft)
                lcyc = cyc if (phase + GAITS['tripod'].leg_offsets[leg]) < 1.0 else cyc + 1
                # Het boek ligt waar de voet LANDT: vanaf de zakkende helft van de zwaai en tijdens de stand erna; bij het
                # begin van een zwaai staat de voet op de (vlakke of boek-)ondergrond waar hij vandaan komt.
                on_book = book_mm is not None and ((lcyc == book_cycle and lp >= 0.25) or (lcyc == book_cycle + 1 and lp < 0.25))
                surface = book_mm if on_book else 0.0
                ct[leg] = bool(zoff is not None and zoff <= surface + 0.5)
        pos, _ = eng.foot_targets(phase, gait, travel_x=0.757, target_speed=1.0, body_sway=True, body_dip=True, contacts=ct)
        prev = pos; out.append(pos)
    return out, eng

base, _ = run(comp=False, contacts_on=False)
nocomp_none, _ = run(comp=True, contacts_on=False)
check("1 zonder contactgegevens (contacts=None) is de uitvoer EXACT gelijk aan de oude gait", base == nocomp_none)

flat, engf = run(book_mm=None)
dev = max(abs(a[leg][2] - b[leg][2]) for a, b in zip(base, flat) for leg in range(6))
check(f"2 vlakke grond met contacten: maximale afwijking van de oude baan {dev:.1f} mm (< 12 mm)", dev < 12.0)

book, engb = run(book_mm=30.0, book_cycle=1)
dz = max(book[k][leg][2] - base[k][leg][2] for k in range(len(base)) for leg in LEFT)
check(f"3 boek 30 mm: minstens een linkervoet staat >= 20 mm hoger dan de normale baan (max {dz:.1f} mm), er zijn landingen gemeld",
      dz >= 20.0 and len(engb.comp.events) >= 1)
right = max(abs(book[k][leg][2] - base[k][leg][2]) for k in range(len(base)) for leg in (0, 1, 2))
check(f"4 rechterpoten (geen schakelaar) blijven exact op de oude baan (afwijking {right:.4f} mm)", right < 1e-9)
jump = max(abs(book[k + 1][leg][2] - book[k][leg][2]) for k in range(len(book) - 1) for leg in LEFT)
jb = max(abs(base[k + 1][leg][2] - base[k][leg][2]) for k in range(len(base) - 1) for leg in LEFT)
check(f"5 geen plotselinge hoogtesprong links (max {jump:.1f} mm per tick; oude baan {jb:.1f} mm)", jump <= jb + 4.0)
last_cycle = book[-int(CYCLE * HZ):]
back = max(abs(last_cycle[k][leg][2] - base[-int(CYCLE * HZ):][k][leg][2]) for k in range(len(last_cycle)) for leg in LEFT)
check(f"6 na het boek (cyclus 4) is de baan weer ~normaal (afwijking {back:.1f} mm < 12 mm)", back < 12.0)

# IK-haalbaarheid van de aangepaste posities, met MutoLib's eigen IK (stille fouten tellen!)
class Cap:
    def write(self, b): return len(b)
    def flush(self): pass
    is_open = True
srv = Servo(Cap()); rec = {i: [] for i in range(6)}
srv.set_angle_leg = lambda leg, ang: rec[leg - 1].append(tuple(ang))
legs = [Leg(i, srv) for i in range(6)]
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    for i, p in enumerate(NEUTRAL_POS): legs[i].move_tip(point3d(*p))
    for pos in book:
        for i, (x, y, z) in enumerate(pos): legs[i].move_tip(point3d(x, y, z))
errs = sum(1 for l in buf.getvalue().splitlines() if "ik Error" in l)
fm = min(a[1] for l in range(6) for a in rec[l]); tb = max(a[2] for l in range(6) for a in rec[l]); tm = min(a[2] for l in range(6) for a in rec[l])
check(f"7 IK: geen onbereikbare punten ({errs} stille fouten); femur min {fm}, tibia {tm}..{tb} (marge tot de -90-grens)", errs == 0 and fm > -85 and tm > -90 and tb < 90)
print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
sys.exit(1 if fails else 0)
