#!/usr/bin/env python3
"""Offline test voor foot_contact_legs.py: nep-poot, meerdere nep-pinnen, nep-klok. Geen hardware."""
import os
import sys
import tempfile

import foot_contact_legs as fcg
import foot_contact_series as fcs
import foot_contact_test as fct

fct.STEP_PERIOD_S = 0.25
fct.STEP_RUNTIME_MS = 250
BASE = [0, -36, -19]
FAILS = []


def check(name, cond, extra=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  {extra}" if extra and not cond else ""))
    if not cond:
        FAILS.append(name)


class Rig:
    """Een bewegende poot (LM, servo 13-15). pin_rules: pin -> ('foot', mm) | ('const', 0/1)."""

    def __init__(self, pin_rules, ids=(13, 14, 15)):
        self.t = 0.0
        self.sent = []
        self.cmd = list(BASE)
        self.ids = ids
        self.rules = pin_rules
        self.epoch = 0
        self.stop_after = None
        self.z0 = fcs.foot_z(BASE)

    def clock(self): return self.t
    def sleep(self, s): self.t += s

    def send(self, a, rt):
        self.sent.append((self.t, list(a), rt))
        self.cmd = list(a)
        if self.stop_after is not None and len(self.sent) >= self.stop_after:
            self.epoch += 1

    def pin(self, p):
        rule = self.rules.get(p, ("const", 1))
        kind, val = rule[0], rule[1]
        if kind == "const":
            return val
        if kind == "band":                      # buurpoot: sluit alleen tussen lo en hi mm boven de grond
            h = fcs.foot_z(self.cmd) - self.z0
            return 0 if val <= h <= rule[2] else 1
        return 0 if fcs.foot_z(self.cmd) <= self.z0 + val + 1e-6 else 1

    def read_all(self, pins):
        return {p: self.pin(p) for p in pins}

    def get_state(self):
        return {"servos": {str(i): v for i, v in zip(self.ids, self.cmd)}, "safety": {"stop_epoch": self.epoch}}

    def test(self):
        fct.SERVOS = self.ids
        return fct.FootContactTest(self.send, lambda: 1, self.get_state, sleep=self.sleep, clock=self.clock,
                                   log=lambda *_: None)


def tmp():
    return os.path.join(tempfile.mkdtemp(), "base.json")


quiet = lambda *_: None

# 1. onbekende pin wordt gevonden; andere poot (pin 16 vast dicht) en losse pinnen worden genegeerd
rig = Rig({16: ("const", 0), 17: ("foot", 12.0), 25: ("const", 0)})
t = rig.test()
r = fcg.run_leg(t, "LM", rig.read_all, 2, 2.0, 2.0, base_file=tmp(), log=quiet)
check("pin GPIO17 eenduidig gevonden", r["pin"] == 17, str(r["pin"]))
check("beide cycli contact", all(x["contact"] for x in r["results"]))
check("geschatte hoogte ~12 mm (+-3.6)", all(abs(x["est"] - 12.0) <= 3.6 for x in r["results"]), str([x["est"] for x in r["results"]]))
check("vast-dichte pinnen (16, 25) niet als contact gezien", all(set(x["pins"]) == {17} for x in r["results"]))

# 2. pin die op sta-hoogte dicht is en bij optillen open gaat -> 0->1 aanwijzing + zelfde pin
rig = Rig({22: ("foot", 0.0)})           # contact precies op sta-hoek
t = rig.test()
r = fcg.run_leg(t, "LM", rig.read_all, 1, 2.0, 2.0, base_file=tmp(), log=quiet)
check("0->1 bij optillen herkend als aanwijzing", r["changed_on_lift"] == [22], str(r["changed_on_lift"]))
check("zelfde pin wordt ook bij het zakken gevonden", r["pin"] == 22, str(r["pin"]))

# 3. geen enkele schakelaar reageert -> geen contact, geen pin, geen onverwachte beweging
rig = Rig({})
t = rig.test()
r = fcg.run_leg(t, "LM", rig.read_all, 2, 2.0, 2.0, base_file=tmp(), log=quiet)
check("geen contact als niets reageert", not any(x["contact"] for x in r["results"]) and r["pin"] is None)
fem = [a[1] for _, a, _ in rig.sent]
check("femur nooit voorbij sta-hoek+1", max(fem) <= BASE[1] + 1, str(max(fem)))
check("nooit hoger dan optil-doel", min(fem) >= t.up[1])

# 4. twee pinnen sluiten tegelijk -> niet eenduidig, wordt niet als pin aangenomen
rig = Rig({17: ("foot", 10.0), 27: ("foot", 10.0)})
t = rig.test()
r = fcg.run_leg(t, "LM", rig.read_all, 1, 2.0, 2.0, base_file=tmp(), log=quiet)
check("twee pinnen tegelijk -> geen eenduidige pin", r["pin"] is None and set(r["results"][0]["pins"]) == {17, 27}, str(r))

# 5. bekende pin (LF=GPIO16): alleen die wordt gevolgd, andere pin sluit niet mee
rig = Rig({16: ("foot", 15.0), 17: ("foot", 5.0)}, ids=(16, 17, 18))
t = rig.test()
r = fcg.run_leg(t, "LF", rig.read_all, 1, 2.0, 2.0, base_file=tmp(), known_pin=16, log=quiet)
check("bekende pin: alleen GPIO16 gezien", r["results"][0]["pins"] == [16], str(r["results"][0]["pins"]))

# 5b. buurpoot sluit tijdens het zakken (gewichtsverschuiving): telt NIET als contact van deze poot
rig = Rig({17: ("foot", 12.0), 25: ("band", 30.0, 40.0)})
t = rig.test()
r = fcg.run_leg(t, "LM", rig.read_all, 1, 2.0, 2.0, base_file=tmp(), log=quiet)
check("buurpoot-pin (25) negeren, eigen pin 17 gebruiken", r["results"][0]["pins"] == [17], str(r["results"][0]["pins"]))
check("contacthoogte ~12 mm, niet ~35 mm van de buurpoot", abs(r["results"][0]["est"] - 12.0) <= 3.6, str(r["results"][0]["est"]))
check("own_pin = 17", r["own_pin"] == 17, str(r["own_pin"]))

# 6. na contact nooit dieper dan de contacthoek; keepalive < 0.55 s
rig = Rig({17: ("foot", 20.0)})
t = rig.test()
r = fcg.run_leg(t, "LM", rig.read_all, 2, 2.0, 2.0, base_file=tmp(), log=quiet)
times = [s[0] for s in rig.sent]
gaps = [b - a for a, b in zip(times, times[1:])]
check("deadman-keepalive: max gat < 0.55 s", max(gaps) < 0.55, f"{max(gaps):.2f}")
check("laatste commando = optil-doel (restore gebeurt in main)", rig.sent[-1][1] == t.up)

# 7. stop-opdracht -> afbreken
rig = Rig({17: ("foot", 10.0)})
rig.stop_after = 15
t = rig.test()
try:
    fcg.run_leg(t, "LM", rig.read_all, 2, 2.0, 2.0, base_file=tmp(), log=quiet)
    stopped = False
except fct.StopRequested:
    stopped = True
n = len(rig.sent)
check("stop_epoch -> StopRequested, hooguit 1 commando extra", stopped and n <= 16, str(n))

# 8. weigert bij afwijkende stand t.o.v. bewaarde sta-hoek
import json
rig = Rig({})
rig.cmd = [0, -36, -8]
t = rig.test()
bf = tmp()
json.dump(BASE, open(bf, "w"))
try:
    fcg.run_leg(t, "LM", rig.read_all, 1, 2.0, 2.0, base_file=bf, log=quiet)
    refused = False
except RuntimeError:
    refused = True
check("weigert bij >6 graad afwijking", refused)

print("\n" + ("ALLES OK" if not FAILS else f"{len(FAILS)} MISLUKT: {FAILS}"))
sys.exit(1 if FAILS else 0)
