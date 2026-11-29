#!/usr/bin/env python3
"""imu_leveler.py -- houdt het lichaam tijdens het lopen waterpas met de IMU (29 nov 2026), standaard UIT.

Gemeten met de kanteltest (29 nov): voorkant omhoog = pitch POSITIEF, linkerkant omhoog = roll NEGATIEF. Pootposities: x > 0 =
rechts, y > 0 = voor, +dz = voet naar het lichaam toe (dat deel van het lichaam zakt).

    fout = IMU - referentie (de stand vlak voor het lopen), licht gefilterd; binnen DEADZONE_DEG telt hij niet (gewoon wiebelen)
    correctiehoek loopt langzaam mee met de fout (KI per seconde), lekt langzaam terug naar 0, begrensd op MAX_DEG
    dz(poot) = y * tan(corr_pitch) + x * tan(corr_roll), begrensd op MAX_MM, voor ALLE poten (zo kantelt het hele voetvlak zonder sprong)

Veilig: zonder referentie niets; oude of ontbrekende metingen of een fout groter dan ABORT_DEG (opgetild, gevallen) -> de correctie
loopt rustig terug naar 0. De uiteindelijke voethoogte blijft binnen [Z_MIN_MM, Z_MAX_MM] ten opzichte van de gewone stand.

    python3 imu_leveler.py --selftest
"""
import math
import sys

KI = 1.0               # correctie per seconde per graad fout (1,5 schoot bij sterk effect + veel vertraging 2 gr door)
DEADZONE_DEG = 0.8
TAU_FILTER_S = 0.2
MAX_DEG = 4.0
MAX_MM = 15.0
MAX_RATE_DEG_S = 4.0
LEAK_TAU_S = 8.0
DECAY_TAU_S = 1.0      # terugloop bij ontbrekende of onbetrouwbare metingen
STALE_S = 0.5
ABORT_DEG = 12.0
Z_MIN_MM, Z_MAX_MM = -25.0, 60.0      # boven 60 kwam het femur tot -89 graden (grens -90)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class ImuLeveler:
    def __init__(self, foot_xy, ki=KI):
        self.xy = list(foot_xy)
        self.ki = ki
        self.ref = None
        self.reset()

    def reset(self):
        self.corr = [0.0, 0.0]          # [roll, pitch] in graden
        self.filt = [0.0, 0.0]

    def set_reference(self, ref):
        """ref = (roll, pitch) van de gewone stand, of None (dan wordt er niet gecorrigeerd)."""
        self.ref = None if ref is None else (float(ref[0]), float(ref[1]))
        self.reset()

    def step(self, dt, sample):
        """sample = (ouderdom_s, roll, pitch) of None. Een keer per gait-tik aanroepen. -> [dz per poot] in mm."""
        if self.ref is None:
            return [0.0] * len(self.xy)
        err = None
        if sample is not None and sample[0] <= STALE_S:
            err = (sample[1] - self.ref[0], sample[2] - self.ref[1])
            if max(abs(err[0]), abs(err[1])) > ABORT_DEG:
                err = None
        for i in range(2):
            if err is None:
                self.filt[i] = 0.0
                self.corr[i] -= self.corr[i] * min(1.0, dt / DECAY_TAU_S)
                continue
            self.filt[i] += (err[i] - self.filt[i]) * min(1.0, dt / TAU_FILTER_S)
            e = math.copysign(max(0.0, abs(self.filt[i]) - DEADZONE_DEG), self.filt[i])
            self.corr[i] += clamp(self.ki * e * dt, -MAX_RATE_DEG_S * dt, MAX_RATE_DEG_S * dt)
            self.corr[i] -= self.corr[i] * min(1.0, dt / LEAK_TAU_S)
            self.corr[i] = clamp(self.corr[i], -MAX_DEG, MAX_DEG)
        tr, tp = math.tan(math.radians(self.corr[0])), math.tan(math.radians(self.corr[1]))
        return [clamp(y * tp + x * tr, -MAX_MM, MAX_MM) for x, y in self.xy]

    def apply(self, positions, neutral, dt, sample):
        """positions + de correctie; de hoogte t.o.v. de gewone stand blijft binnen [Z_MIN_MM, Z_MAX_MM] (tenzij hij daar al buiten lag)."""
        out = []
        for (x, y, z), (_, _, nz), dz in zip(positions, neutral, self.step(dt, sample)):
            if dz:
                lo, hi = min(Z_MIN_MM, z - nz), max(Z_MAX_MM, z - nz)
                z = nz + clamp(z - nz + dz, lo, hi)
            out.append((x, y, z))
        return out


def _selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    XY = [(155, 207), (229, 0), (155, -207), (-155, -207), (-229, 0), (-155, 207)]     # RF RM RR LR LM LF
    RF, RM, RR, LR, LM, LF = range(6)
    DT = 0.02

    def sim(terrain, seconds, effect=1.0, lag=0.15, rock=0.0, ref=(-1.7, 0.3), leveler=None, imu_hz=15.0):
        """terrain(t) -> (roll, pitch) die het lichaam zonder correctie zou hebben. Het lichaam volgt de correctie 'lag' s later,
        voor een deel 'effect'. -> (tijden, werkelijke scheefstand per tik, leveler, dz per tik)."""
        lv = leveler or ImuLeveler(XY)
        if leveler is None:
            lv.set_reference(ref)
        hist = [(0.0, 0.0)] * (int(round(lag / DT)) + 1)
        ts, tilt, dzs, last, last_t = [], [], [], None, -9.0
        for k in range(int(seconds / DT)):
            t = k * DT
            c = hist[0]
            body = tuple(terrain(t)[i] - effect * c[i] + rock * math.sin(2 * math.pi * 1.25 * t + i) for i in range(2))
            if t - last_t >= 1.0 / imu_hz - 1e-9:
                last, last_t = (ref[0] + body[0], ref[1] + body[1]), t
            dzs.append(lv.step(DT, (t - last_t, last[0], last[1])))
            hist = hist[1:] + [tuple(lv.corr)]
            ts.append(t)
            tilt.append(body)
        return ts, tilt, lv, dzs

    lv = ImuLeveler(XY)
    check('1 zonder referentie: geen correctie', lv.step(DT, (0.0, 5.0, 5.0)) == [0.0] * 6)
    lv.set_reference((0.0, 0.0))
    for _ in range(50):
        dz = lv.step(DT, (0.0, 0.0, 3.0))                    # neus omhoog
    check(f'2 neus omhoog: voorpoten naar het lichaam (+), achterpoten eruit (-), middenpoten niets ({dz[RF]:+.1f} / {dz[RR]:+.1f})',
          dz[RF] > 3 and dz[LF] > 3 and dz[RR] < -3 and dz[LR] < -3 and abs(dz[RM]) < 1e-9 and abs(dz[LM]) < 1e-9)
    lv.set_reference((0.0, 0.0))
    for _ in range(50):
        dz = lv.step(DT, (0.0, -3.0, 0.0))                   # linkerkant omhoog = roll negatief
    check(f'3 linkerkant omhoog: linkerpoten naar het lichaam (+), rechterpoten eruit (-) ({dz[LM]:+.1f} / {dz[RM]:+.1f})',
          min(dz[LF], dz[LM], dz[LR]) > 2 and max(dz[RF], dz[RM], dz[RR]) < -2)
    ts, tilt, lv, dzs = sim(lambda t: (-3.0, 4.0), 5.0)
    late = [p for t, p in zip(ts, tilt) if t > 3.0]
    check(f'4 blijvende helling (roll -3, pitch +4): binnen 3 s teruggebracht tot ~1,2 gr (rest {late[-1][0]:+.1f} / {late[-1][1]:+.1f})',
          all(abs(r) <= 1.4 and abs(p) <= 1.5 for r, p in late))
    check('5 ... zonder doorschieten naar de andere kant', max(r for r, _ in tilt) <= 0.0 and min(p for _, p in tilt) >= 0.0)
    ts, tilt, lv, dzs = sim(lambda t: (0.0, 4.0 if t < 4.0 else 0.0), 12.0)
    check(f'6 helling weg: correctie loopt terug (na 8 s nog {lv.corr[1]:+.2f} gr, scheefstand {tilt[-1][1]:+.2f})',
          abs(lv.corr[1]) < 0.8 and abs(tilt[-1][1]) < 0.8 and min(p for _, p in tilt) > -3.5)
    ts, tilt, lv, dzs = sim(lambda t: (0.0, 0.0), 10.0, rock=1.0)
    big = max(abs(v) for d in dzs for v in d)
    check(f'7 vlakke vloer met gewoon wiebelen (1 gr): vrijwel geen correctie (grootste {big:.2f} mm)', big < 1.0)
    ok, worst = True, 0.0
    for effect in (0.4, 0.7, 1.0, 1.5, 2.0):
        for lag in (0.05, 0.15, 0.3, 0.4):
            ts, tilt, lv, _ = sim(lambda t: (0.0, 4.0), 10.0, effect=effect, lag=lag)
            end = [p for t, p in zip(ts, tilt) if t > 7.0]
            swing = max(p[1] for p in end) - min(p[1] for p in end)
            worst = max(worst, swing)
            ok = ok and swing < 0.6 and abs(end[-1][1]) < 4.0 and min(p[1] for p in tilt) > -1.5
    check(f'8 onzeker effect (0,4-2x) en vertraging (0,05-0,4 s): komt tot rust, geen slingering (grootste rest {worst:.2f} gr)', ok)
    lv = ImuLeveler(XY)
    lv.set_reference((0.0, 0.0))
    for _ in range(500):
        dz = lv.step(DT, (0.0, -11.0, 11.0))
    check(f'9 grote helling: correctie begrensd op {MAX_DEG} gr en {MAX_MM} mm',
          max(abs(v) for v in dz) <= MAX_MM + 1e-9 and abs(lv.corr[0]) <= MAX_DEG and abs(lv.corr[1]) <= MAX_DEG)
    lv.set_reference((0.0, 0.0))
    prev, jump = [0.0] * 6, 0.0
    for k in range(200):
        dz = lv.step(DT, (0.0, 0.0, 8.0 if k < 100 else -8.0))
        jump = max(jump, max(abs(a - b) for a, b in zip(dz, prev)))
        prev = dz
    check(f'10 geen sprongen: hooguit {jump:.2f} mm per tik', jump <= 0.6)
    for name, sample in (('geen meting', None), ('oude meting', (2.0, 0.0, 5.0)), ('opgetild (30 gr)', (0.0, 0.0, 30.0))):
        lv.set_reference((0.0, 0.0))
        for _ in range(100):
            lv.step(DT, (0.0, 0.0, 5.0))
        before = lv.corr[1]
        first = lv.step(DT, sample)[RF]
        for _ in range(150):
            lv.step(DT, sample)
        check(f'11 {name}: correctie loopt rustig terug ({before:.1f} -> {lv.corr[1]:.2f} gr), geen sprong',
              before > 1.0 and first > 0.9 * (207 * math.tan(math.radians(before))) - 0.5 and abs(lv.corr[1]) < 0.2)
    neutral = [(x, y, -94.0) for x, y in XY]
    lv.set_reference((0.0, 0.0))
    for _ in range(300):
        out = lv.apply([(x, y, -94.0 + 60.0) for x, y in XY], neutral, DT, (0.0, 0.0, 10.0))
    check(f'12 hoge voet plus correctie: nooit boven {Z_MAX_MM} mm (kreeg {max(p[2] + 94 for p in out):.1f})',
          max(p[2] + 94 for p in out) <= Z_MAX_MM + 1e-9 and out[RR][2] + 94 < 60.0)
    lv.set_reference((0.0, 0.0))
    for _ in range(300):
        out = lv.apply([(x, y, -94.0 - 15.0) for x, y in XY], neutral, DT, (0.0, 0.0, 10.0))
    check(f'13 gezakte voet plus correctie: nooit onder {Z_MIN_MM} mm (kreeg {min(p[2] + 94 for p in out):.1f})',
          min(p[2] + 94 for p in out) >= Z_MIN_MM - 1e-9)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(_selftest() if '--selftest' in sys.argv else print(__doc__) or 0)
