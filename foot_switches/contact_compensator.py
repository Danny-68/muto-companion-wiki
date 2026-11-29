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

Zoeken (optioneel, search=True, standaard UIT): heeft een voet in de stand SEARCH_AFTER_TICKS achter elkaar geen contact, dan
zakt hij SEARCH_STEP_MM per tick tot de schakelaar sluit, hooguit SEARCH_MAX_MM onder de hoogte waarop de stand begon (en nooit lager
dan SEARCH_MAX_MM onder de normale grond). Na SEARCH_UNTIL_TICK zakt hij niet meer (dan komt de wissel naar de andere groep). Alleen
omlaag; bij contact trekt hij het stukje terug dat hij door de vertraging te ver is gegaan. Bij de volgende zwaai gaat de hoogte vloeiend
terug naar de normale baan. Op vlakke grond (run 2) duurt het hooguit 0,08 s voor contact, en valt alleen RR heel kort weg na 0,74 s.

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
SEARCH_AFTER_TICKS = 10 # 0,20 s achter elkaar geen contact in de stand: gaan zoeken
SEARCH_UNTIL_TICK = 30  # na 0,60 s stand niet verder zakken (stand duurt 0,80 s)
SEARCH_STEP_MM = 1.0    # per tick omlaag (50 mm/s)
SEARCH_MAX_MM = 15.0    # hooguit zoveel omlaag


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class ContactCompensator:
    def __init__(self, legs, offsets_mm=None, lag_ticks=LAG_TICKS, land_step_mm=LAND_STEP_MM, search=False):
        """offsets_mm = {poot: mm}: hoogte boven de belaste stand waarop DIE schakelaar al sluit (verschilt per poot, gemeten
        28 nov 2026: 0..12,6 mm). Die wordt van de geschatte hoogte afgetrokken, anders blijft een vroeg sluitende poot te hoog
        staan en draagt hij geen gewicht. adjust() moet precies een keer per poot per tick (20 ms) worden aangeroepen."""
        self.legs = set(legs)
        self.offsets = dict(offsets_mm or {})
        self.lag = int(lag_ticks)
        self.land_step = float(land_step_mm)
        self.search = bool(search)
        self.searches = []          # (leg, gezakt in mm, gevonden True/False) per stand waarin gezocht is
        self.state = {l: {"was_swing": False, "base": 0.0, "hold": 0.0, "cur": 0.0, "planted": False,
                          "cnt": 0, "early": False, "z_first": 0.0, "swing_t": None,
                          "stance_k": None, "gap": 0, "touch": 0, "searching": False, "start": 0.0, "floor": 0.0,
                          "depth": 0.0, "level": 0.0, "rec": None, "hist": deque(maxlen=max(self.lag, 1))} for l in self.legs}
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

    def _search(self, leg, st, z_est, contact):
        """Stand zonder contact: de voet zakt rustig (verlaagt hold) tot de schakelaar sluit. st['depth'] = totaal gezakt."""
        if contact is None:                                    # geen verse gegevens: niets doen
            st["gap"] = st["touch"] = 0
            return
        if contact:
            st["gap"] = 0
            if not st["searching"]:
                return
            st["touch"] += 1                                   # bij contact meteen niet verder zakken
            if st["touch"] >= DEBOUNCE_TICKS:
                # door de vertraging is de opdracht al lager dan de echte voet: terug naar waar hij raakte
                z = st["cur"] if z_est is None else z_est
                st["hold"] = clamp(z - self.offsets.get(leg, 0.0) - PRELOAD_MM, st["hold"], st["start"])
                st["searching"] = False
                st["depth"] = st["level"] - st["hold"]
                self.searches[st["rec"]] = (leg, round(st["depth"], 1), True)
            return
        st["touch"] = 0
        st["gap"] += 1
        if st["gap"] < SEARCH_AFTER_TICKS or st["stance_k"] >= SEARCH_UNTIL_TICK or st["hold"] <= st["floor"]:
            return
        if not st["searching"]:
            st["searching"], st["start"] = True, st["hold"]
            if st["rec"] is None:
                st["rec"] = len(self.searches)
                self.searches.append((leg, 0.0, False))
        st["hold"] = max(st["floor"], st["hold"] - SEARCH_STEP_MM)
        st["depth"] = st["level"] - st["hold"]
        self.searches[st["rec"]] = (leg, round(st["depth"], 1), False)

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
            if st["was_swing"] or st["stance_k"] is None:     # begin van een stand
                if not st["planted"]:
                    st["hold"] = st["cur"] = 0.0
                st.update(stance_k=0, gap=0, touch=0, searching=False, rec=None, depth=0.0, level=st["hold"],
                          floor=max(st["hold"] - SEARCH_MAX_MM, -SEARCH_MAX_MM))
            else:
                st["stance_k"] += 1
            st["was_swing"] = False
            if self.search:
                self._search(leg, st, z_est, contact)
            st["cur"] = self._toward(st["cur"], st["hold"])
            z_off = st["cur"]
        else:
            if not st["was_swing"]:                           # begin van een nieuwe zwaai
                st.update(was_swing=True, base=st["cur"], planted=False, cnt=0, early=False, searching=False, depth=0.0)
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
    # -- zoeken van een zwevende voet (search=True) ------------------------------------------------
    S = lambda off=0.0: ContactCompensator([0], {0: off}, search=True)
    c = ContactCompensator([0])
    z, _ = run(c, surface=-10.0)
    check("18 zoeken UIT (standaard): kuil van 10 mm, baan exact gelijk aan open-loop", same(z, nominal(1)) and not c.searches)
    ok = True
    for lag in (2, 3, 4, 5, 6, 7):
        for off in (0.7, 2.5, 3.3, 5.0, 12.6):
            c = S(off)
            z, _ = run(c, cycles=4, off=off, true_lag=lag)
            ok = ok and not c.searches and same(z, nominal(4))
    check("19 vlakke grond (vertraging 0,04-0,14 s, alle sluit-hoogtes): niet zoeken, baan exact gelijk", ok)
    res = []
    for lag in (2, 3, 4, 5, 6, 7):
        c = S()
        z, _ = run(c, surface=-10.0, true_lag=lag)
        res.append((lag, z[2 * HALF - 1], c.searches))
    check("20 kuil 10 mm: voet vindt de grond en stopt tussen -15 en -8 mm (vertraging 0,04-0,14 s)",
          all(-15.0 - 1e-9 <= h <= -8.0 and len(sr) == 1 and sr[0][2] for _, h, sr in res))
    print("   eindhoogte bij kuil 10 mm per echte vertraging: " + ", ".join(f"{l * 20} ms -> {h:.0f} mm" for l, h, _ in res))
    c = S()
    z, _ = run(c, surface=-10.0)
    stance = z[HALF:2 * HALF]
    first = next(i for i, v in enumerate(stance) if v < -0.01)
    steps = [stance[i + 1] - stance[i] for i in range(len(stance) - 1)]
    check(f"21 begint pas na 0,2 s zonder contact (stap {first}), zakt hooguit 1 mm per tick, trekt hooguit een paar mm terug",
          first >= SEARCH_AFTER_TICKS - 1 and min(steps) >= -SEARCH_STEP_MM - 1e-9 and max(steps) <= LAND_STEP_MM + 1e-9
          and max(stance[first:]) <= 1e-9)
    c = S()
    z, _ = run(c, surface=-30.0)
    check("22 kuil 30 mm: stopt precies op -15 mm, gemeld als niet gevonden",
          abs(min(z) + SEARCH_MAX_MM) < 1e-9 and abs(z[2 * HALF - 1] + SEARCH_MAX_MM) < 1e-9 and c.searches == [(0, 15.0, False)])
    c = S()
    z, _ = run(c, cycles=3, contact_fn=lambda k, t: False)
    nom_step = max(abs(a - b) for a, b in zip(nominal(3)[1:], nominal(3)))
    check("23 kapotte schakelaar (nooit contact): nooit dieper dan -15 mm en geen sprong in de zwaai daarna",
          min(z) >= -SEARCH_MAX_MM - 1e-9 and max(abs(z[i + 1] - z[i]) for i in range(len(z) - 1)) <= nom_step + 2.0)
    c = S()
    z, _ = run(c, contact_fn=lambda k, t: not (HALF + 12 <= k < HALF + 17))
    check("24 contact 0,1 s kwijt midden in de stand: niet zoeken", not c.searches and same(z, nominal(1)))
    c = S()
    z, _ = run(c, contact_fn=lambda k, t: k < HALF + SEARCH_UNTIL_TICK - 3)
    check("25 contact pas laat in de stand kwijt (zoals RR): niet zoeken", not c.searches and same(z, nominal(1)))
    c = S()
    z, _ = run(c, surface=-10.0, none=True)
    check("26 geen contactgegevens (None): niet zoeken", not c.searches and same(z, nominal(1)))
    c = S()
    z, _ = run(c, contact_fn=lambda k, t: HALF - 8 <= k < HALF)
    check(f"27 te hoog vastgehouden voet zonder contact zakt maximaal 15 mm (eind {z[-1]:.0f} mm)",
          len(c.events) == 1 and c.events[0][2] - PRELOAD_MM >= 10.0 and abs(z[-1] - (z[HALF + 6] - SEARCH_MAX_MM)) < 6.0
          and len(c.searches) == 1 and c.searches[0][1] <= SEARCH_MAX_MM + 1e-9)
    c = S(12.6)
    z, _ = run(c, surface=-20.0, off=12.6)
    check(f"28 vroeg sluitende schakelaar (12,6 mm), kuil 20 mm: zoekt en stopt tussen -15 en -5 mm (kreeg {z[-1]:.1f})",
          -15.0 - 1e-9 <= z[-1] <= -5.0 and len(c.searches) == 1 and c.searches[0][2])
    c = S(12.6)
    z, _ = run(c, surface=-10.0, off=12.6)
    check("29 BEPERKING: zo'n schakelaar ziet een kuil ondieper dan zijn sluit-hoogte niet (geen zoeken)", not c.searches)
    c = S()
    z, _ = run(c, contact_fn=lambda k, t: k >= HALF + 18)
    check("30 na gevonden contact blijft de voet stil", c.searches[0][2] and max(z[HALF + 24:]) - min(z[HALF + 24:]) < 1e-9)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(_selftest() if "--selftest" in sys.argv else print(__doc__) or 0)
