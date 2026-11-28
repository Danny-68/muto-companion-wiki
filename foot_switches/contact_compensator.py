#!/usr/bin/env python3
"""contact_compensator.py -- laat een zwaaiende voet stoppen met zakken zodra zijn schakelaar sluit ("landen op iets").

Zonder dit volgt elke poot een vaste baan (open-loop): komt een voet op een boek terecht, dan blijft de poot naar de vaste
hoogte doorduwen en tilt zo het lichaam op (gezien 22 nov 2026 met een boek van 3 cm). Met deze compensatie:

  zwaai, voet zakt (swing_t >= ARM_T)  : schakelaar sluit (2 metingen) -> de poot houdt de huidige hoogte vast, min PRELOAD_MM
                                          zodat de voet belast staat
  stand                                : de voet blijft op die vastgehouden hoogte (dus op het boek), het lichaam wordt niet opgeduwd
  volgende zwaai                       : de vastgehouden hoogte zakt via (1 - t) terug naar de normale baan

Veiligheid: schakelaar nog dicht terwijl de voet hoog in de lucht hoort te zijn (zwaai 0,2-0,4: vastzittend) = die zwaai niet vertrouwen;
contact bij een te hoge voet (> HOLD_MAX_MM + PRELOAD_MM) telt niet; vastgehouden hoogte begrensd [HOLD_MIN_MM, HOLD_MAX_MM];
contact=None (geen/oude gegevens) = geen compensatie.

    python3 contact_compensator.py --selftest
"""
import math
import sys

ARM_T = 0.55            # pas vanaf dit deel van de zwaai (voet zakt) telt een contact
EARLY_FROM = 0.20       # tussen EARLY_FROM en EARLY_T hoort de voet hoog in de lucht te zijn (z_off ~35-60 mm):
EARLY_T = 0.40          # een dichte schakelaar daar = vastzittend/onbetrouwbaar -> deze zwaai niet vertrouwen.
                        # (Vóór EARLY_FROM is hij nog even dicht omdat de voet net loskomt: dat is normaal.)
DEBOUNCE_TICKS = 2
PRELOAD_MM = 3.0
HOLD_MIN_MM = -3.0
HOLD_MAX_MM = 40.0
Z_OFF_MAX_MM = 64.0     # totale voethoogte boven de normale grond mag nooit hoger dan dit (tenzij de normale baan zelf hoger is): houdt de femur ruim binnen +-90
MAX_STEP_MM = 2.0       # per tick (20 ms): de poot gaat zacht naar de vastgehouden hoogte, geen sprong


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class ContactCompensator:
    def __init__(self, legs, offsets_mm=None):
        """offsets_mm = {poot: mm}: hoogte boven de belaste stand waarop DIE schakelaar al sluit (verschilt per poot, gemeten
        28 nov 2026: 0..11,7 mm). Die wordt van de gemeten hoogte afgetrokken, anders blijft een vroeg sluitende poot op vlakke
        grond te hoog staan en draagt hij geen gewicht."""
        self.legs = set(legs)
        self.offsets = dict(offsets_mm or {})
        self.state = {l: {"was_swing": False, "base": 0.0, "hold": 0.0, "cur": 0.0, "planted": False, "cnt": 0, "early": False,
                          "z_first": 0.0} for l in self.legs}
        self.events = []            # (leg, swing_t, z_off_mm) bij elke landing

    def adjust(self, leg, swing_t, pos, nz, contact):
        """pos = (x, y, z) van de normale baan, nz = neutrale z, swing_t = voortgang van de zwaai (0..1, geeased) of None in stand.
        -> (x, y, z) met aangepaste hoogte."""
        st = self.state[leg]
        x, y, z = pos
        if swing_t is None:                                   # stand
            st["was_swing"] = False
            if not st["planted"]:
                st["hold"] = st["cur"] = 0.0
            else:
                st["cur"] += clamp(st["hold"] - st["cur"], -MAX_STEP_MM, MAX_STEP_MM)
            return (x, y, nz + st["cur"])
        if not st["was_swing"]:                               # begin van een nieuwe zwaai
            st.update(was_swing=True, base=st["cur"], planted=False, cnt=0, early=False)
        if st["planted"]:
            st["cur"] += clamp(st["hold"] - st["cur"], -MAX_STEP_MM, MAX_STEP_MM)
            return (x, y, nz + st["cur"])
        z_off = st["base"] * (1.0 - swing_t) + (z - nz)       # (z - nz) = de normale zwaai-opening
        z_off = min(z_off, max(z - nz, Z_OFF_MAX_MM))
        if contact is True and EARLY_FROM <= swing_t < EARLY_T:
            st["early"] = True
        off = self.offsets.get(leg, 0.0)
        if contact is True and swing_t >= ARM_T and not st["early"] and z_off <= HOLD_MAX_MM + PRELOAD_MM + off:
            st["cnt"] += 1
            if st["cnt"] == 1:
                st["z_first"] = z_off            # hoogte bij de EERSTE contactmeting = het oppervlak (de debounce laat de voet nog doorzakken)
        else:
            st["cnt"] = 0
        if st["cnt"] >= DEBOUNCE_TICKS:
            st["planted"] = True
            st["hold"] = clamp(st["z_first"] - off - PRELOAD_MM, HOLD_MIN_MM, HOLD_MAX_MM)
            st["cur"] = z_off
            self.events.append((leg, swing_t, st["z_first"]))
            st["cur"] += clamp(st["hold"] - st["cur"], -MAX_STEP_MM, MAX_STEP_MM)
            z_off = st["cur"]
        else:
            st["cur"] = z_off                    # zolang niet geland: gewoon de normale baan (voor een vloeiende overgang)
        return (x, y, nz + z_off)


def _selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    NZ, LIFT, TICKS = -93.6, 60.0, 80                         # 80 ticks per zwaai (0,8 s bij 100 Hz-model)

    def swing_pos(t):
        return (0.0, 0.0, NZ + math.sin(math.pi * t) * LIFT)

    def run_cycle(c, surface_mm=None, contact_fn=None, leg=0):
        """Een zwaai (TICKS stappen) + een stand (TICKS stappen). Het oppervlak ligt surface_mm boven de normale grond
        (None = niets in de weg: contact pas als de voet op nominaal grondniveau 0 is)."""
        zs = []
        for i in range(TICKS):
            t = (i + 1) / TICKS
            p = swing_pos(t)
            z_off_nom = p[2] - NZ
            contact = contact_fn(t) if contact_fn else None
            out = c.adjust(leg, t, p, NZ, contact)
            zs.append(out[2] - NZ)
        for i in range(TICKS):
            out = c.adjust(leg, None, (0.0, 0.0, NZ), NZ, True)
            zs.append(out[2] - NZ)
        return zs

    def surface_contact(h):
        """Contact als de (nominaal) gevolgde voethoogte op of onder het oppervlak h ligt; voet 'ziet' hem pas als hij daar is."""
        return lambda t: (math.sin(math.pi * t) * LIFT) <= h and t >= 0.5

    c = ContactCompensator([0])
    zs = run_cycle(c, contact_fn=surface_contact(0.0))
    check("1 vlakke grond: voet landt op ~0 mm en blijft daar (max afwijking < 4 mm)", abs(zs[-1]) < 4.0 and abs(zs[TICKS - 1]) < 4.0)

    c = ContactCompensator([0])
    zs = run_cycle(c, contact_fn=surface_contact(30.0))
    check("2 boek 30 mm: poot stopt met zakken rond 27 mm (30 - 3 voorbelasting)", 22.0 <= zs[-1] <= 31.0)
    check("3 ... en houdt die hoogte de hele stand vast", max(zs[TICKS:]) - min(zs[TICKS:]) < 1e-9 and zs[TICKS] > 20.0)
    check("4 er is precies een landing gemeld", len(c.events) == 1 and c.events[0][2] > 20.0)

    zs2 = run_cycle(c, contact_fn=surface_contact(0.0))        # tweede cyclus, nu weer op vlakke grond
    check("5 volgende zwaai begint op de vastgehouden hoogte en daalt zonder sprong terug naar ~0",
          zs2[0] > 20.0 and abs(zs2[TICKS - 1]) < 4.0 and all(abs(zs2[i + 1] - zs2[i]) < 4.0 for i in range(2 * TICKS - 1)))

    c = ContactCompensator([0])
    zs = run_cycle(c, contact_fn=lambda t: True)               # schakelaar altijd dicht (vastzittend)
    check("6 vastzittende schakelaar (altijd dicht) wordt genegeerd: normale baan, geen landing", not c.events and abs(zs[TICKS - 1]) < 1e-6)

    c = ContactCompensator([0])
    zs = run_cycle(c, contact_fn=None)
    check("7 geen contactgegevens (None): exact de normale baan, geen vastgehouden hoogte", not c.events and abs(zs[TICKS - 1]) < 1e-6 and abs(zs[-1]) < 1e-6)

    c = ContactCompensator([0])
    zs = run_cycle(c, contact_fn=surface_contact(80.0))        # 'oppervlak' hoger dan de voet kan komen: te hoog = niet geloven
    check("8 onmogelijk hoog contact (voet hoger dan HOLD_MAX) leidt niet tot een vastgehouden hoogte > 40 mm",
          max(zs) <= 60.0 + 1e-6 and (not c.events or c.events[0][2] <= HOLD_MAX_MM + PRELOAD_MM + 1e-6))

    c = ContactCompensator([0])
    glitch = lambda t: True if 0.70 <= t <= 0.71 else False    # een enkele meting (1 tick) mag niet landen
    zs = run_cycle(c, contact_fn=glitch)
    check("9 een enkele valse contactmeting (1 tick) landt niet (debounce 2)", not c.events)

    c = ContactCompensator([0, 1])
    z0 = run_cycle(c, contact_fn=surface_contact(30.0), leg=0)
    z1 = run_cycle(c, contact_fn=None, leg=1)
    check("10 twee poten hebben elk hun eigen toestand: leg 0 landt op 30 mm, leg 1 (geen contact) blijft op de normale baan",
          z0[-1] > 20.0 and abs(z1[-1]) < 1e-6 and [e[0] for e in c.events] == [0])
    # sluit-hoogte per poot: de schakelaar van deze poot sluit al 11,7 mm boven de belaste stand
    def early_switch(surface, off):
        return lambda t: (math.sin(math.pi * t) * LIFT) <= surface + off and t >= 0.5
    c = ContactCompensator([0], {0: 11.7})
    zs = run_cycle(c, contact_fn=early_switch(30.0, 11.7))
    check("11 vroeg sluitende schakelaar (11,7 mm) op boek 30 mm: vastgehouden hoogte blijft rond 27 mm, niet 39", 20.0 <= zs[-1] <= 31.0)
    c_no = ContactCompensator([0])
    zs_no = run_cycle(c_no, contact_fn=early_switch(30.0, 11.7))
    check("12 ... zonder correctie zou dezelfde poot duidelijk hoger blijven staan", zs_no[-1] > zs[-1] + 6.0)
    c = ContactCompensator([0], {0: 11.7})
    zs = run_cycle(c, contact_fn=early_switch(0.0, 11.7))
    check("13 vlakke grond met vroege schakelaar: poot eindigt op ~0 mm (draagt gewoon gewicht)", -3.0 - 1e-9 <= zs[-1] <= 2.0)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(_selftest() if "--selftest" in sys.argv else print(__doc__) or 0)
