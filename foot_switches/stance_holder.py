#!/usr/bin/env python3
"""stance_holder.py -- houdt de sta-stand van de looppas vast zolang de driver stilstaat (29 nov 2026).

Waarom: 0,6 s na de laatste opdracht geeft mutod zijn veiligheidsstop (stay_put) en de STM32 zet dan RF, RR en LM terug in zijn eigen
standaardstand (voet 5-8 mm hoger), terwijl RM, LR en LF blijven staan. Door de stand steeds opnieuw te sturen gebeurt dat niet.

De veiligheidsstop zelf blijft ongewijzigd:
- valt de driver uit (of hangt hij), dan stopt het sturen en grijpt de deadman van mutod gewoon in;
- na een uitdrukkelijke stop (robot.stop / "muto stop": mutods stop_epoch verandert) wordt er niets meer gestuurd, tot er een
  nieuwe loopopdracht komt (arm());
- is mutods stand niet te lezen, dan wordt er niets gestuurd.

    python3 stance_holder.py --selftest
"""
import sys

HOLD_PERIOD_S = 0.2        # ruim binnen de deadman van 0,6 s


class StanceHolder:
    def __init__(self, get_stop_epoch, send, log=lambda msg: None):
        """get_stop_epoch() -> int (mag een fout geven); send() stuurt de sta-stand opnieuw naar alle poten."""
        self._epoch_fn, self._send, self._log = get_stop_epoch, send, log
        self.armed = False
        self.epoch = None
        self.sent = 0

    def _read(self):
        try:
            return int(self._epoch_fn())
        except Exception as exc:                  # geen contact met mutod: nooit blind sturen
            self._log(f'sta-stand vasthouden: stop_epoch niet leesbaar ({exc})')
            return None

    def arm(self):
        """Aanroepen na de eerste neutrale stand en bij het begin van elke nieuwe loopbeweging."""
        self.epoch = self._read()
        self.armed = self.epoch is not None
        return self.armed

    def tick(self, idle):
        """Periodiek aanroepen. -> True als de stand opnieuw is gestuurd."""
        if not self.armed or not idle:
            return False
        now = self._read()
        if now is None:
            return False                          # volgende tik opnieuw proberen
        if now != self.epoch:
            self.armed = False
            self._log('sta-stand vasthouden gestopt: er is een stopopdracht gegeven')
            return False
        self._send()
        self.sent += 1
        return True


def _selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1

    box = {'epoch': 3, 'fail': False, 'sends': 0}

    def epoch():
        if box['fail']:
            raise ConnectionError('weg')
        return box['epoch']

    def send():
        box['sends'] += 1

    h = StanceHolder(epoch, send)
    check('1 niet gewapend: niets sturen', not h.tick(True) and box['sends'] == 0)
    check('2 wapenen lukt en stuurt zelf niets', h.arm() and box['sends'] == 0)
    check('3 stilstand: sturen', h.tick(True) and h.tick(True) and box['sends'] == 2)
    check('4 tijdens het lopen: niets sturen, blijft gewapend', not h.tick(False) and h.armed and box['sends'] == 2)
    box['fail'] = True
    check('5 mutod onleesbaar: niets sturen', not h.tick(True) and box['sends'] == 2)
    box['fail'] = False
    check('6 daarna gaat het weer door', h.tick(True) and box['sends'] == 3)
    box['epoch'] = 4
    check('7 stopopdracht: meteen niets meer sturen', not h.tick(True) and not h.armed and box['sends'] == 3)
    check('8 ... ook niet bij latere tikken', not h.tick(True) and not h.tick(True) and box['sends'] == 3)
    check('9 een nieuwe loopopdracht (arm) zet het weer aan', h.arm() and h.tick(True) and box['sends'] == 4)
    box['epoch'] = 5
    check('10 stop tijdens het lopen: na afloop niet vasthouden', not h.tick(False) and not h.tick(True) and box['sends'] == 4)
    box['fail'] = True
    check('11 wapenen zonder contact met mutod mislukt', not h.arm() and not h.tick(True))
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(_selftest() if '--selftest' in sys.argv else print(__doc__) or 0)
