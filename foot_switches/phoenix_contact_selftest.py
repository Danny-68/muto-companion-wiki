#!/usr/bin/env python3
"""phoenix_contact_selftest.py -- offline (in de container: MutoLib nodig voor phoenix_gait): de hele gait met contact-compensatie
tegen een nagebouwd terrein. Geen robot, geen GPIO.

    docker cp ... ; docker exec humble_run bash -c 'cd /root && python3 phoenix_contact_selftest.py'
"""
import io, contextlib, math, sys
sys.path.insert(0, "/root"); sys.path.insert(0, "/home/pi/muto/MutoLib/MutoLib"); sys.path.insert(0, "/home/pi")
from phoenix_gait import PhoenixGait, GAITS, NEUTRAL_POS, NEUTRAL_ORIG, apply_neutral_adjust
from contact_compensator import ContactCompensator
from MutoLib import Servo, Leg, point3d

fails = 0
def check(name, cond):
    global fails
    print(f"[{'OK  ' if cond else 'FAIL'}] {name}"); fails += 0 if cond else 1

HZ, CYCLE = 50, 1.6
LEFT = (3, 4, 5)
ALL = (0, 1, 2, 3, 4, 5)
OFFS = {0: 0.7, 1: 0.0, 2: 12.6, 3: 3.3, 4: 2.5, 5: 0.7}      # gemeten sluit-hoogtes per poot-index
def run(book_mm=None, book_cycle=1, comp=True, lift=60.0, contacts_on=True, cycles=4, sensors=ALL, book_legs=LEFT, lag=5,
        search=False, dead=()):
    gait = GAITS["tripod"]; gait.lift_height = lift
    eng = PhoenixGait()
    if comp: eng.comp = ContactCompensator(sensors, {l: OFFS[l] for l in sensors}, search=search)
    prev = None; out = []
    n = int(cycles * CYCLE * HZ)
    for k in range(n):
        phase = (k / HZ / CYCLE) % 1.0
        cyc = int(k / HZ / CYCLE)
        ct = None
        if contacts_on:
            ct = {}
            for leg in sensors:
                # de ECHTE voet loopt 'lag' ticks achter op de opdracht (gemeten 29 nov 2026: ~0,10 s = 5 ticks)
                zoff = None if len(out) < lag else out[-lag][leg][2] - NEUTRAL_POS[leg][2]
                lp = (phase + GAITS['tripod'].leg_offsets[leg]) % 1.0          # fase van DEZE poot (zwaai = eerste helft)
                lcyc = cyc if (phase + GAITS['tripod'].leg_offsets[leg]) < 1.0 else cyc + 1
                # Het boek ligt waar de voet LANDT: vanaf de zakkende helft van de zwaai en tijdens de stand erna; bij het
                # begin van een zwaai staat de voet op de (vlakke of boek-)ondergrond waar hij vandaan komt.
                on_book = book_mm is not None and leg in book_legs and ((lcyc == book_cycle and lp >= 0.25) or (lcyc == book_cycle + 1 and lp < 0.25))
                surface = book_mm if on_book else 0.0
                ct[leg] = bool(zoff is not None and zoff <= surface + OFFS[leg] + 0.5) and leg not in dead   # eigen sluit-hoogte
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
only_left, _ = run(book_mm=30.0, book_cycle=1, sensors=LEFT)
right = max(abs(only_left[k][leg][2] - base[k][leg][2]) for k in range(len(base)) for leg in (0, 1, 2))
check(f"4 poten ZONDER schakelaar (hier gesimuleerd: rechts) blijven exact op de oude baan (afwijking {right:.4f} mm)", right < 1e-9)
jump = max(abs(book[k + 1][leg][2] - book[k][leg][2]) for k in range(len(book) - 1) for leg in ALL)
jb = max(abs(base[k + 1][leg][2] - base[k][leg][2]) for k in range(len(base) - 1) for leg in ALL)
check(f"5 geen plotselinge hoogtesprong, alle poten (max {jump:.1f} mm per tick; oude baan {jb:.1f} mm)", jump <= jb + 4.0)
last_cycle = book[-int(CYCLE * HZ):]
back = max(abs(last_cycle[k][leg][2] - base[-int(CYCLE * HZ):][k][leg][2]) for k in range(len(last_cycle)) for leg in LEFT)
check(f"6 na het boek (cyclus 4) is de baan weer ~normaal (afwijking {back:.1f} mm < 12 mm)", back < 12.0)

allbook, enga = run(book_mm=30.0, book_cycle=1, book_legs=ALL)
dz_r = max(allbook[k][leg][2] - base[k][leg][2] for k in range(len(base)) for leg in (0, 1, 2))
dz_l = max(allbook[k][leg][2] - base[k][leg][2] for k in range(len(base)) for leg in LEFT)
check(f"8 boek onder alle zes: zowel links ({dz_l:.1f} mm) als rechts ({dz_r:.1f} mm) landt op het boek", dz_l >= 18.0 and dz_r >= 18.0)
flat_low = min(flat[k][leg][2] - base[k][leg][2] for k in range(len(base)) for leg in ALL)
flat_high = max(flat[k][leg][2] - base[k][leg][2] for k in range(len(base)) for leg in ALL)
check(f"9 vlakke grond met per-poot sluit-hoogtes: alle poten blijven binnen -4..+4 mm van de oude baan ({flat_low:.1f}..{flat_high:.1f})",
      flat_low >= -4.0 and flat_high <= 4.0)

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
    for pos in book + allbook:
        for i, (x, y, z) in enumerate(pos): legs[i].move_tip(point3d(x, y, z))
errs = sum(1 for l in buf.getvalue().splitlines() if "ik Error" in l)
fm = min(a[1] for l in range(6) for a in rec[l]); tb = max(a[2] for l in range(6) for a in rec[l]); tm = min(a[2] for l in range(6) for a in rec[l])
check(f"7 IK: geen onbereikbare punten ({errs} stille fouten); femur min {fm}, tibia {tm}..{tb} (marge tot de -90-grens)", errs == 0 and fm > -85 and tm > -90 and tb < 90)
# per-poot neutrale correctie (radiaal / hoogte)
orig = list(NEUTRAL_ORIG)
apply_neutral_adjust({1: (0.0, -4.0), 4: (17.0, 0.0)})
check("10 RM 4 mm lager, LM 17 mm verder naar buiten (-x), andere poten ongewijzigd",
      NEUTRAL_POS[1] == (orig[1][0], orig[1][1], orig[1][2] - 4.0) and abs(NEUTRAL_POS[4][0] - (orig[4][0] - 17.0)) < 1e-9
      and NEUTRAL_POS[4][2] == orig[4][2] and all(NEUTRAL_POS[i] == orig[i] for i in (0, 2, 3, 5)))
apply_neutral_adjust({1: (0.0, -4.0), 4: (17.0, 0.0)})
check("11 twee keer toepassen stapelt niet", abs(NEUTRAL_POS[4][0] - (orig[4][0] - 17.0)) < 1e-9)
adj, _ = run(book_mm=30.0, book_cycle=1, book_legs=ALL)
rec = {i: [] for i in range(6)}
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    legs = [Leg(i, srv) for i in range(6)]
    for pos in adj:
        for i, (x, y, z) in enumerate(pos): legs[i].move_tip(point3d(x, y, z))
errs = sum(1 for l in buf.getvalue().splitlines() if "ik Error" in l)
fm = min(a[1] for l in range(6) for a in rec[l]); tm = min(a[2] for l in range(6) for a in rec[l]); tb = max(a[2] for l in range(6) for a in rec[l])
check(f"12 met correcties + boek: IK zonder stille fouten ({errs}), femur min {fm}, tibia {tm}..{tb}", errs == 0 and fm > -85 and -90 < tm and tb < 90)
apply_neutral_adjust({})
check("13 leeg toepassen = origineel hersteld", NEUTRAL_POS == orig)
try:
    apply_neutral_adjust({4: (40.0, 0.0)}); check("14 te grote aanpassing geweigerd", False)
except ValueError:
    check("14 te grote aanpassing geweigerd", True)

# -- zoeken van een zwevende voet: hele gait ------------------------------------------------------
flat_s, engs = run(search=True)
dev = max(abs(a[leg][2] - b[leg][2]) for a, b in zip(base, flat_s) for leg in ALL)
check(f"15 zoeken aan, vlakke grond: niet gezocht ({len(engs.comp.searches)}x), baan gelijk aan de oude (afwijking {dev:.2f} mm)",
      not engs.comp.searches and dev < 1e-9)
hole, engh = run(book_mm=-12.0, book_cycle=1, book_legs=(5,), search=True)
low = min(hole[k][5][2] - base[k][5][2] for k in range(len(base)))
others = max(abs(hole[k][leg][2] - base[k][leg][2]) for k in range(len(base)) for leg in range(5))
found = [s for s in engh.comp.searches if s[0] == 5 and s[2]]
check(f"16 kuil 12 mm onder linksvoor: die poot zakt {-low:.1f} mm en vindt grond; andere poten blijven gelijk ({others:.2f} mm)",
      -15.0 - 1e-6 <= low <= -8.0 and found and others < 1e-9)
back = max(abs(hole[k][5][2] - base[k][5][2]) for k in range(len(base) - int(CYCLE * HZ), len(base)))
check(f"17 na de kuil is de baan weer normaal (afwijking {back:.2f} mm)", back < 1.0)
dead, engd = run(search=True, dead=ALL)
low = min(dead[k][leg][2] - base[k][leg][2] for k in range(len(base)) for leg in ALL)
jump = max(abs(dead[k + 1][leg][2] - dead[k][leg][2]) for k in range(len(dead) - 1) for leg in ALL)
check(f"18 slechtste geval, geen enkele schakelaar sluit: nooit meer dan 15 mm lager ({-low:.1f}), geen sprong ({jump:.1f} mm/tick)",
      low >= -15.0 - 1e-6 and jump <= jb + 4.0)
mix, engm = run(book_mm=30.0, book_cycle=1, book_legs=ALL, search=True)
dz = max(mix[k][leg][2] - base[k][leg][2] for k in range(len(base)) for leg in ALL)
jump = max(abs(mix[k + 1][leg][2] - mix[k][leg][2]) for k in range(len(mix) - 1) for leg in ALL)
check(f"19 boek en zoeken samen: landingen blijven ({len(engm.comp.events)}), hoogte {dz:.1f} mm, geen sprong ({jump:.1f} mm/tick)",
      len(engm.comp.events) >= 1 and dz >= 18.0 and jump <= jb + 4.0)
apply_neutral_adjust({1: (0.0, -4.0)})          # zoals de driver nu
adj_dead, _ = run(search=True, dead=ALL)
adj_mix, _ = run(book_mm=30.0, book_cycle=1, book_legs=ALL, search=True)
rec = {i: [] for i in range(6)}
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    legs = [Leg(i, srv) for i in range(6)]
    for pos in adj_dead + adj_mix + hole:
        for i, (x, y, z) in enumerate(pos): legs[i].move_tip(point3d(x, y, z))
errs = sum(1 for l in buf.getvalue().splitlines() if "ik Error" in l)
fm = min(a[1] for l in range(6) for a in rec[l]); fx = max(a[1] for l in range(6) for a in rec[l])
tm = min(a[2] for l in range(6) for a in rec[l]); tb = max(a[2] for l in range(6) for a in rec[l])
check(f"20 IK bij zoeken (ook slechtste geval): geen stille fouten ({errs}), femur {fm}..{fx}, tibia {tm}..{tb}",
      errs == 0 and -85 < fm and fx < 90 and -90 < tm and tb < 90)
apply_neutral_adjust({})

# -- IMU-waterpas bovenop compensatie en zoeken: bereikbaarheid ------------------------------------
from imu_leveler import ImuLeveler
apply_neutral_adjust({1: (0.0, -4.0)})
def angles(seqs):
    global rec
    rec = {i: [] for i in range(6)}
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        legs = [Leg(i, srv) for i in range(6)]
        for pos in seqs:
            for i, (x, y, z) in enumerate(pos): legs[i].move_tip(point3d(x, y, z))
    a = [x for l in range(6) for x in rec[l]]
    return (sum(1 for l in buf.getvalue().splitlines() if "ik Error" in l), min(v[1] for v in a), max(v[1] for v in a),
            min(v[2] for v in a), max(v[2] for v in a))
plain, worst = [], []
for roll, pitch in ((11, 11), (-11, 11), (11, -11), (-11, -11)):
    for seq in (run(search=True, dead=ALL)[0], run(book_mm=30.0, book_cycle=1, book_legs=ALL, search=True)[0]):
        lv = ImuLeveler([(p[0], p[1]) for p in NEUTRAL_POS]); lv.set_reference((0.0, 0.0))
        for _ in range(400): lv.step(0.02, (0.0, roll, pitch))
        plain += seq
        worst += [lv.apply(pos, NEUTRAL_POS, 0.02, (0.0, roll, pitch)) for pos in seq]
e0, fm0, fx0, tm0, tb0 = angles(plain)
errs, fm, fx, tm, tb = angles(worst)
check(f"21 IK met volle waterpas ({len(worst)} standen): geen stille fouten ({errs}); femur {fm}..{fx} (zonder waterpas {fm0}..{fx0}), "
      f"tibia {tm}..{tb} (zonder {tm0}..{tb0}); alles binnen -88..88", errs == 0 and fm >= -87 and fm >= fm0 - 2 and fx < 88 and -88 < tm and tb < 88)
apply_neutral_adjust({})

print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
sys.exit(1 if fails else 0)
