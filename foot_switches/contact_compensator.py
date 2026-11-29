#!/usr/bin/env python3
"""contact_compensator.py -- laat een zwaaiende voet stoppen met zakken zodra zijn schakelaar sluit ("landen op iets").

Zonder dit volgt elke poot een vaste baan (open-loop): komt een voet op een boek terecht, dan blijft de poot naar de vaste
hoogte doorduwen en tilt zo het lichaam op (gezien 22 nov 2026 met een boek van 3 cm). Met deze compensatie:

  zwaai, voet zakt (swing_t >= ARM_T)  : schakelaar sluit (2 metingen) -> de echte voet loopt LAG_TICKS achter op de opdracht, dus
                                          het oppervlak ligt op de hoogte die LAG_TICKS geleden is OPGEDRAGEN; de poot gaat daarheen
                                          (min sluit-hoogte van die schakelaar, min PRELOAD_MM zodat de voet belast staat)
  stand                                : de voet blijft op die vastgehouden hoogte (dus op het boek), het lichaam wordt niet opgeduwd
  volgende zwaai                       : de vastgehouden hoogte zakt via (1 - t) terug naar de normale baan

Veiligheid: schakelaar nog dicht terwijl de voet in de lucht hoort te zijn (zwaai EARLY_FROM..EARLY_T: vastzittend) = die zwaai niet
vertrouwen; contact lager dan MIN_OBSTACLE_MM boven de normale grond = gewone grond, niets doen (open-loop); contact bij een te hoge
voet (> HOLD_MAX_MM + PRELOAD_MM) telt niet; vastgehouden hoogte begrensd [0, HOLD_MAX_MM]; contact=None (geen/oude gegevens) = geen
compensatie.

Metingen uit run 2 (29 nov 2026, vlak, 50 Hz): bij het neerkomen loopt de voet 0,05-0,13 s achter (mediaan 0,10 s); bij het optillen
gaat de schakelaar pas open op zwaai 0,12-0,24. Contact dat pas in de stand binnenkomt telt niet: met 0,10 s vertraging hoort daar
een oppervlak van hooguit ~5 mm bij, dus gewone grond.

    python3 contact_compensator.py --selftest
"""
import math
import sys
from collections import deque

ARM_T = 0.55            # pas vanaf dit deel van de zwaai (voet zakt) telt een contact
EARLY_FROM = 0.35       # tussen EARLY_FROM en EARLY_T hoort de voet in de lucht te zijn: een dichte schakelaar daar =
EARLY_T = 0.55          # vastzittend/onbetrouwbaar -> deze zwaai niet vertrouwen. (Tot ~0,24 is nog dicht normaal: voet komt los.)
DEBOUNCE_TICKS = 2
LAG_TICKS = 5           # 5 x 20 ms = 0,10 s: zoveel loopt de echte voet achter op de opdracht (gemeten bij het neerkomen)
MIN_OBSTACLE_MM = 10.0  # geschat oppervlak lager dan dit boven de normale grond = gewone grond: niets aanpassen
PRELOAD_MM = 3.0
HOLD_MAX_MM = 40.0
Z_OFF_MAX_MM = 64.0     # totale voethoogte boven de normale grond mag nooit hoger dan dit (tenzij de normale baan zelf hoger is): houdt de femur ruim binnen +-90
MAX_STEP_MM = 2.0       # per tick (20 ms): zakken naar de vastgehouden hoogte, geen sprong
LAND_STEP_MM = 5.0      # per tick: na een landing sneller OMHOOG, anders duwt de poot intussen het lichaam op


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class ContactCompensator:
    def __init__(self, legs, offsets_mm=None, lag_ticks=LAG_TICKS, land_step_mm=LAND_STEP_MM):
        """offsets_mm = {poot: mm}: hoogte boven de belaste stand waarop DIE schakelaar al sluit (verschilt per poot, gemeten
        28 nov 2026: 0..12,6 mm). Die wordt van de geschatte hoogte afgetrokken, anders blijft een vroeg sluitende poot te hoog
        staan en draagt hij geen gewicht. adjust() moet precies een keer per poot per tick (20 ms) worden aangeroepen."""
        self.legs = set(legs)
        self.offsets = dict(offsets_mm or {})
        self.lag = int(lag_ticks)
        self.land_step = float(land_step_mm)
        self.state = {l: {"was_swing": False, "base": 0.0, "hold": 0.0, "cur": 0.0, "planted": False,
                          "cnt": 0, "early": False, "z_first": 0.0, "swing_t": None,
                          "hist": deque(maxlen=max(self.lag, 1))} for l in self.legs}
        self.events = []            # (leg, swing_t, geschatte oppervlaktehoogte incl. sluit-hoogte) bij elke landing

    def _toward(self, cur, target):
        return cur + clamp(target - cur, -MAX_STEP_MM, self.land_step)

    def _sense(self, leg, st, swing_t, z_est, contact):
        """Telt contactmetingen; zet planted + hold zodra er op een echt obstakel is geland."""
        if contact is not True:
            st["cnt"] = 0
            return
        off = self.offsets.get(leg, 0.0)
        if st["cnt"] == 0:
            if z_est > HOLD_MAX_MM + PRELOAD_MM + off:        # voet kan daar nog niets raken: niet geloven
                return
            st["z_first"] = z_est             # hoogte bij de EERSTE contactmeting = het oppervlak
        st["cnt"] += 1
        if st["cnt"] >= DEBOUNCE_TICKS and st["z_first"] - off >= MIN_OBSTACLE_MM:
            st["planted"] = True
            st["hold"] = clamp(st["z_first"] - off - PRELOAD_MM, 0.0, HOLD_MAX_MM)
            self.events.append((leg, swing_t, st["z_first"]))

    def adjust(self, leg, swing_t, pos, nz, contact):
        """pos = (x, y, z) van de normale baan, nz = neutrale z, swing_t = voortgang van de zwaai (0..1, geeased) of None in stand.
        -> (x, y, z) met aangepaste hoogte."""
        st = self.state[leg]
        x, y, z = pos
        hist = st["hist"]
        # hoogte (boven neutraal) die LAG ticks geleden is opgedragen = waar de echte voet NU ongeveer is
        z_est = (hist[0] if hist else 0.0) if self.lag > 0 else None
        st["swing_t"] = swing_t
        if swing_t is None:                                   # stand
            st["was_swing"] = False
            if st["planted"]:
                st["cur"] = self._toward(st["cur"], st["hold"])
            else:
                st["hold"] = st["cur"] = 0.0
            z_off = st["cur"]
        else:
            if not st["was_swing"]:                           # begin van een nieuwe zwaai
                st.update(was_swing=True, base=st["cur"], planted=False, cnt=0, early=False)
            if not st["planted"]:
                z_off = st["base"] * (1.0 - swing_t) + (z - nz)   # (z - nz) = de normale zwaai-opening
                st["cur"] = z_off = min(z_off, max(z - nz, Z_OFF_MAX_MM))
                if contact is True and EARLY_FROM <= swing_t < EARLY_T:
                    st["early"] = True
                if swing_t >= ARM_T and not st["early"]:
                    self._sense(leg, st, swing_t, z_off if z_est is None else z_est, contact)
                else:
                    st["cnt"] = 0
            if st["planted"]:
                st["cur"] = self._toward(st["cur"], st["hold"])
            z_off = st["cur"]
        hist.append(z_off)
        return (x, y, nz + z_off)


def _selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    NZ, LIFT, HALF = -93.6, 60.0, 40                          # 40 ticks zwaai + 40 ticks stand (0,8 s elk bij 50 Hz)

    def ease(f):
        return 0.5 - 0.5 * math.cos(math.pi * f)

    def run(c, cycles=1, surface=0.0, off=0.0, true_lag=5, contact_fn=None, leg=0, none=False):
        """Gesimuleerde poot: de ECHTE voet volgt de opdracht true_lag ticks later en kan niet door het oppervlak (surface mm
        boven de normale grond, ligt er vanaf de zakkende helft van de eerste zwaai t/m de eerste stand). De schakelaar sluit
        als de echte voet binnen 'off' mm van wat eronder ligt is. -> (opgedragen hoogtes, echte-voet-onder-oppervlak)."""
        cmd, push = [0.0] * 20, []
        for k in range(cycles * 2 * HALF):
            i = k % (2 * HALF)
            t = ease((i + 1) / HALF) if i < HALF else None
            under = surface if (k < 2 * HALF and k >= HALF // 2) else 0.0
            real = max(under, cmd[-true_lag])
            contact = None if none else (contact_fn(k, t) if contact_fn else real <= under + off + 0.5)
            p = (0.0, 0.0, NZ + (math.sin(math.pi * t) * LIFT if t is not None else 0.0))
            z = c.adjust(leg, t, p, NZ, contact)[2] - NZ
            cmd.append(z)
            if under > 0 and i >= HALF:
                push.append(max(0.0, under - z))
        return cmd[20:], push

    def nominal(cycles):
        return [math.sin(math.pi * ease((k % (2 * HALF) + 1) / HALF)) * LIFT if k % (2 * HALF) < HALF else 0.0
                for k in range(cycles * 2 * HALF)]

    def same(a, b):
        return max(abs(x - y) for x, y in zip(a, b)) < 1e-6

    ok = True
    for lag in (2, 3, 4, 5, 6, 7):
        for off in (0.7, 2.5, 3.3, 5.0, 12.6):
            c = ContactCompensator([0], {0: off})
            z, _ = run(c, cycles=4, off=off, true_lag=lag)
            ok = ok and not c.events and same(z, nominal(4))
    check("1 vlakke grond, vertraging 0,04-0,14 s, alle sluit-hoogtes: geen landing, baan exact gelijk aan open-loop", ok)

    c = ContactCompensator([0])
    z, push = run(c, cycles=2, surface=30.0)
    check(f"2 boek 30 mm: poot houdt ~27 mm vast (kreeg {z[2 * HALF - 1]:.1f})", 22.0 <= z[2 * HALF - 1] <= 32.0)
    check("3 ... en houdt die hoogte vast voor de rest van de stand", max(z[HALF + 8:2 * HALF]) - min(z[HALF + 8:2 * HALF]) < 1e-9)
    check("4 er is precies een landing gemeld", len(c.events) == 1)
    nxt = z[2 * HALF - 1:]
    nom_step = max(abs(a - b) for a, b in zip(nominal(2)[1:], nominal(2)))
    check("5 volgende cyclus (vlak) gaat zonder sprong terug naar de normale baan",
          max(abs(nxt[i + 1] - nxt[i]) for i in range(len(nxt) - 1)) <= nom_step + 2.0 and abs(z[-1]) < 1e-6)

    c = ContactCompensator([0])
    z, _ = run(c, contact_fn=lambda k, t: True)
    check("6 vastzittende schakelaar (altijd dicht): geen landing, normale baan", not c.events and same(z, nominal(1)))
    c = ContactCompensator([0])
    z, _ = run(c, surface=30.0, none=True)
    check("7 geen contactgegevens (None): exact de normale baan", not c.events and same(z, nominal(1)))
    c = ContactCompensator([0])
    z, _ = run(c, contact_fn=lambda k, t: t is not None and t >= ARM_T)
    check("8 onmogelijk hoog contact: nooit meer dan HOLD_MAX vastgehouden", max(z[HALF:]) <= HOLD_MAX_MM + 1e-6)
    c = ContactCompensator([0])
    z, _ = run(c, contact_fn=lambda k, t: k == 30)
    check("9 een enkele valse meting (1 tick) landt niet", not c.events)
    c = ContactCompensator([0, 1])
    z0, _ = run(c, surface=30.0, leg=0)
    z1, _ = run(c, none=True, leg=1)
    check("10 elke poot heeft zijn eigen toestand", z0[-1] > 20.0 and same(z1, nominal(1)) and [e[0] for e in c.events] == [0])
    c = ContactCompensator([0], {0: 12.6})
    z, _ = run(c, surface=30.0, off=12.6)
    check(f"11 vroeg sluitende schakelaar (12,6 mm) op boek 30 mm: ~27 mm vast (kreeg {z[-1]:.1f})", 22.0 <= z[-1] <= 32.0)
    c_no = ContactCompensator([0])
    z_no, _ = run(c_no, surface=30.0, off=12.6)
    check("12 ... zonder die correctie zou de poot duidelijk hoger blijven staan", z_no[-1] > z[-1] + 6.0)

    def late_open(limit):                                     # schakelaar blijft na het optillen dicht tot zwaai 'limit'
        def f(k, t):
            return (t is not None and t < limit) or (HALF - 8 <= k < 2 * HALF)
        return f
    c = ContactCompensator([0])
    run(c, contact_fn=late_open(0.30))
    check("13 schakelaar pas open op zwaai 0,30 (RR in run 2: 0,24): zwaai wordt wel vertrouwd", len(c.events) == 1)
    c = ContactCompensator([0])
    run(c, contact_fn=late_open(0.50))
    check("14 schakelaar nog dicht op zwaai 0,50: zwaai niet vertrouwd", not c.events)
    c = ContactCompensator([0])
    z, _ = run(c, contact_fn=lambda k, t: HALF <= k < 2 * HALF)
    check("15 contact dat pas in de stand binnenkomt: niets aanpassen", not c.events and same(z, nominal(1)))
    c_old = ContactCompensator([0], lag_ticks=0)
    z_old, push_old = run(c_old, surface=30.0)
    c = ContactCompensator([0])
    z, push = run(c, surface=30.0)
    m, m_old = sum(push) / len(push), sum(push_old) / len(push_old)
    check(f"16 met vertragingscorrectie duwt de poot veel minder onder het oppervlak ({m:.1f} mm tegen {m_old:.1f} mm gemiddeld)",
          m < 0.5 * m_old)
    res = []
    for lag in (3, 4, 5, 6, 7, 9):
        c = ContactCompensator([0])
        z, _ = run(c, surface=30.0, true_lag=lag)
        res.append((lag, z[-1], len(c.events)))
    check("17 echte vertraging 0,06-0,14 s (gemeten 0,05-0,13; correctie vast 0,10 s): altijd een landing, hoogte 12..40 mm",
          all(n == 1 and 12.0 <= h <= 40.0 for lag, h, n in res if lag <= 7))
    print("   vastgehouden hoogte op 30 mm per echte vertraging: " + ", ".join(f"{l * 20} ms -> {h:.0f} mm" for l, h, _ in res))
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(_selftest() if "--selftest" in sys.argv else print(__doc__) or 0)
