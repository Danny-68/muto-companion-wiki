#!/usr/bin/env python3
"""Offline logica-test voor foot_contact_test.py -- geen hardware, geen mutod,
geen GPIO. Een nep-poot + nep-vloer + nep-klok bootsen de omgeving na."""
import sys

import foot_contact_test as fct

BASE = [0, -36, -19]          # zoals in robot.state: LF sta-hoeken
FAILS = []


def check(name, cond, extra=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  {extra}" if extra and not cond else ""))
    if not cond:
        FAILS.append(name)


class Rig:
    def __init__(self, floor_s=None, base=BASE, pin_script=None, pressed_after_lift=False):
        """floor_s: de poot raakt de grond zodra de gecommandeerde s <= floor_s
        (s=1 omhoog, s=0 sta-hoek). None = nooit contact."""
        self.t = 0.0
        self.sent = []                 # (tijd, hoeken, runtime)
        self.base = list(base)
        self.floor_s = floor_s
        self.pressed_after_lift = pressed_after_lift
        self.epoch = 0
        self.epoch_change_at_send = None   # na zoveel verstuurde commando's verandert stop_epoch
        self.pin_script = pin_script       # lijst van 0/1 voor de eerste leesacties
        self.reads = 0
        self.femur = base[1]

    def clock(self):
        return self.t

    def sleep(self, s):
        self.t += s

    def send(self, angles, rt):
        self.sent.append((self.t, list(angles), rt))
        self.femur = angles[1]
        if self.epoch_change_at_send is not None and len(self.sent) >= self.epoch_change_at_send:
            self.epoch += 1

    def _s_now(self):
        return (self.femur - self.base[1]) / fct.LIFT_DELTA[1]

    def read_pin(self):
        self.reads += 1
        if self.pin_script is not None and self.reads <= len(self.pin_script):
            return self.pin_script[self.reads - 1]
        if self.pressed_after_lift and self._s_now() >= 0.99:
            return 0
        if self.floor_s is not None and self._s_now() <= self.floor_s + 1e-9:
            return 0
        return 1

    def get_state(self):
        return {"servos": {str(i): v for i, v in zip(fct.SERVOS, self.base)},
                "safety": {"stop_epoch": self.epoch}}

    def test(self, **kw):
        return fct.FootContactTest(self.send, self.read_pin, self.get_state, sleep=self.sleep,
                                   clock=self.clock, log=lambda *_: None, **kw)


def femurs(rig):
    return [a[1] for _, a, _ in rig.sent]


def tibias(rig):
    return [a[2] for _, a, _ in rig.sent]


# 1. contact op halve hoogte: poot stopt daar en gaat niet verder omlaag
r = Rig(floor_s=0.5)
t = r.test()
t.prepare()
res = t.run_cycle()
check("contact gevonden bij verhoging", res["contact"] is True)
check("contact-stap is ~halverwege", 7 <= res["step"] <= 9, str(res))
check("nooit dieper omlaag gestuurd dan de contact-hoek (hoogste femur = contact-hoek)",
      max(femurs(r)) == res["angles"][1], f"{femurs(r)}")
check("contact-hoek wordt vastgehouden (>=2 keepalives op die hoek)",
      femurs(r).count(res["angles"][1]) >= 2, f"{femurs(r)}")
check("laatste commando is terug-omhoog", r.sent[-1][1] == t.up, str(r.sent[-1]))

# 2. hogere verhoging -> eerder contact (monotoon)
steps = []
for fl in (0.8, 0.5, 0.2):
    rr = Rig(floor_s=fl)
    tt = rr.test()
    tt.prepare()
    steps.append(tt.run_cycle()["step"])
check("hogere verhoging = eerdere stop (monotoon)", steps[0] < steps[1] < steps[2], str(steps))

# 3. geen contact: nooit voorbij sta-hoek + marge
r = Rig(floor_s=None)
t = r.test()
t.prepare()
res = t.run_cycle()
check("zonder vloer: contact=False", res["contact"] is False)
check("femur nooit voorbij sta-hoek+1 (marge)", max(femurs(r)) <= BASE[1] + 1, str(max(femurs(r))))
check("tibia nooit voorbij sta-hoek-1 (marge)", min(tibias(r)) >= BASE[2] - 1, str(min(tibias(r))))
check("servo-hoeken binnen -90..90", all(-90 <= x <= 90 for _, a, _ in r.sent for x in a))

# 4. nooit hoger dan het optil-doel
check("nooit hoger dan optil-doel", min(femurs(r)) >= t.up[1] and max(tibias(r)) <= t.up[2])

# 5. schakelaar blijft dicht in de lucht -> niet doorgaan, niets omlaag
r = Rig(floor_s=None, pressed_after_lift=True)
t = r.test()
t.prepare()
try:
    t.run_cycle()
    ok = False
except RuntimeError:
    ok = True
check("schakelaar dicht in de lucht -> RuntimeError", ok)
check("na die fout geen omlaag-commando's", max(femurs(r)) <= t.up[1] + 0 and len(r.sent) <= 3, str(femurs(r)))

# 6. debounce: een enkele valse 0 stopt de poot niet
r = Rig(floor_s=None, pin_script=[1, 0, 1, 1])   # 1e lees (na lift)=1, dan 1 glitch
t = r.test()
t.prepare()
res = t.run_cycle()
check("enkele glitch geen contact (debounce)", res["contact"] is False, str(res))

# 7. stop-opdracht breekt af en daarna gaan er GEEN commando's meer uit
r = Rig(floor_s=None)
r.epoch_change_at_send = 6
t = r.test()
t.prepare()
try:
    t.run_cycle()
    stopped = False
except fct.StopRequested:
    stopped = True
n_at_stop = len(r.sent)
check("stop_epoch -> StopRequested", stopped)
check("na de stop is er hooguit 1 commando extra gestuurd", n_at_stop <= 6 + 1, str(n_at_stop))

# 8. weigert bij niet-sta-houding (poot al omhoog / onbekende stand)
for bad in ([0, -10, -19], [0, -36, 5], [0, -80, -19]):
    r = Rig(base=bad)
    t = r.test()
    try:
        t.prepare()
        ok = False
    except RuntimeError:
        ok = True
    check(f"weigert stand {bad}", ok)

# 9. keepalive: nooit langer dan 0.5 s zonder commando tijdens een hele cyclus (deadman = 0.6 s)
r = Rig(floor_s=0.5)
t = r.test()
t.prepare()
t.run_cycle()
times = [x[0] for x in r.sent]
gaps = [b - a for a, b in zip(times, times[1:])]
check("deadman-keepalive: max gat < 0.55 s", max(gaps) < 0.55, f"max gat {max(gaps):.2f}s")

# 10. restore gaat naar de gemeten uitgangshoek
r = Rig(floor_s=0.5)
t = r.test()
t.prepare()
t.run_cycle()
t.restore()
check("restore -> uitgangshoek", r.sent[-1][1] == BASE and r.sent[-1][2] == 700, str(r.sent[-1]))

# 11. bewaarde sta-hoek wordt gebruikt (geen drift) en te grote afwijking wordt geweigerd
r = Rig(base=[0, -37, -15])                       # gemeten, 4 graden gedreven tibia
t = r.test()
t.prepare(saved_base=[0, -36, -19])
check("base = bewaarde originele, niet de gedreven meting", t.base == [0, -36, -19], str(t.base))
t.restore()
check("restore gaat naar de bewaarde originele", r.sent[-1][1] == [0, -36, -19], str(r.sent[-1]))
r = Rig(base=[0, -37, -8])
t = r.test()
try:
    t.prepare(saved_base=[0, -36, -19]); ok = False
except RuntimeError:
    ok = True
check("weigert als meting >6 graad van bewaarde afwijkt", ok)

print("\n" + ("ALLES OK" if not FAILS else f"{len(FAILS)} MISLUKT: {FAILS}"))
sys.exit(1 if FAILS else 0)
