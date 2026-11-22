#!/usr/bin/env python3
"""Offline test voor foot_contact_series.py: nep-poot, nep-blok (dikte in mm), nep-klok.
Geen hardware, geen mutod, geen GPIO."""
import sys

import foot_contact_series as fcs
import foot_contact_test as fct

BASE = [0, -36, -19]
FAILS = []


def check(name, cond, extra=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  {extra}" if extra and not cond else ""))
    if not cond:
        FAILS.append(name)


class Rig:
    def __init__(self):
        self.t = 0.0
        self.sent = []
        self.cmd = list(BASE)
        self.block_mm = 0.0          # hoogte van het blok onder de voet
        self.epoch = 0
        self.stop_after_sends = None
        self.z0 = fcs.foot_z(BASE)

    def clock(self): return self.t
    def sleep(self, s): self.t += s

    def send(self, angles, rt):
        self.sent.append((self.t, list(angles), rt))
        self.cmd = list(angles)
        if self.stop_after_sends is not None and len(self.sent) >= self.stop_after_sends:
            self.epoch += 1

    def read_pin(self):
        # contact zodra de voet op of onder de blokbovenkant komt
        return 0 if fcs.foot_z(self.cmd) <= self.z0 + self.block_mm + 1e-6 else 1

    def get_state(self):
        return {"servos": {str(i): v for i, v in zip(fct.SERVOS, self.cmd)},
                "safety": {"stop_epoch": self.epoch}}

    def test(self):
        return fct.FootContactTest(self.send, self.read_pin, self.get_state, sleep=self.sleep,
                                   clock=self.clock, log=lambda *_: None)


def make_ask(rig, answers, prompts):
    it = iter(answers)

    def ask(prompt):
        prompts.append(prompt)
        a = next(it)
        try:
            rig.block_mm = float(str(a).replace(",", "."))
        except ValueError:
            pass
        return str(a)
    return ask


# geometrie-sanity
up = [BASE[0] + fct.LIFT_DELTA[0], BASE[1] + fct.LIFT_DELTA[1], BASE[2] + fct.LIFT_DELTA[2]]
h = fcs.lift_height_mm(BASE, up)
check("optilhoogte ~35-50 mm (berekend)", 35 <= h <= 50, f"{h:.1f}")
per_step = h / fct.STEP_COUNT
check("~2-4 mm per stap", 2 <= per_step <= 4, f"{per_step:.2f}")

# 1. reeks met verschillende diktes
rig = Rig()
t = rig.test()
rows_written = []
prompts = []
answers = ["0", "10", "20", "30", "5", ""]
rows = fcs.run_series(t, make_ask(rig, answers, prompts), 10, writer=rows_written.append, log=lambda *_: None)
check("5 proeven uitgevoerd, leeg antwoord stopt", len(rows) == 5, str(len(rows)))
steps = [r["step"] for r in rows]
check("dikker blok = eerdere stop (0>5>10>20>30 mm)",
      steps[0] >= steps[4] > steps[1] > steps[2] > steps[3], str(steps))
check("alle proeven gaven contact", all(r["contact"] for r in rows))
errs = [abs(r["est_height_mm"] - r["thickness_mm"]) for r in rows]
check("geschatte hoogte binnen ~1 stap (3.5 mm) van de dikte", max(errs) <= 3.6, f"{errs}")
check("writer kreeg elke proef", len(rows_written) == 5)

# 2. tussen proeven staat de poot weer omhoog; nooit hoger/dieper dan toegestaan
check("laatste commando na reeks = optil-doel (restore gebeurt in main)", rig.sent[-1][1] == t.up, str(rig.sent[-1]))
fem = [a[1] for _, a, _ in rig.sent]
tib = [a[2] for _, a, _ in rig.sent]
check("femur nooit voorbij sta-hoek+1", max(fem) <= BASE[1] + 1, str(max(fem)))
check("nooit hoger dan optil-doel", min(fem) >= t.up[1] and max(tib) <= t.up[2])

# 3. ongeldige invoer: te dik, tekst, negatief -> opnieuw vragen, geen beweging
rig = Rig()
t = rig.test()
prompts = []
n0 = None
rows = fcs.run_series(t, make_ask(rig, ["99", "abc", "-3", "12", ""], prompts), 3, log=lambda *_: None)
check("ongeldige invoer wordt opnieuw gevraagd (4 prompts voor 1 proef + stop)", len(prompts) == 5, str(len(prompts)))
check("alleen de geldige proef (12 mm) werd uitgevoerd", len(rows) == 1 and rows[0]["thickness_mm"] == 12.0)

# 4. zonder blok bij stoppen: wel contact? (dikte 0 = sta-hoek)
rig = Rig()
t = rig.test()
rows = fcs.run_series(t, make_ask(rig, ["0", ""], []), 2, log=lambda *_: None)
check("dikte 0: contact bij laatste stappen (sta-hoek)", rows[0]["contact"] and rows[0]["step"] >= fct.STEP_COUNT - 1,
      str(rows[0]))

# 5. te dun blok kan nooit onder de sta-hoek: dikte 0 is de onderkant -> blok 'negatief' wordt geweigerd (zie 3)

# 6. stop-opdracht midden in een proef breekt af, daarna GEEN commando's meer
rig = Rig()
t = rig.test()
rig.stop_after_sends = 12
try:
    fcs.run_series(t, make_ask(rig, ["0", "10", ""], []), 3, log=lambda *_: None)
    stopped = False
except fct.StopRequested:
    stopped = True
n = len(rig.sent)
check("stop_epoch -> StopRequested", stopped)
check("na de stop hooguit 1 extra commando", n <= 13, str(n))

# 7. weigert bij afwijkende stand (drift groter dan MAX_DRIFT_DEG t.o.v. bewaarde)
rig = Rig()
rig.cmd = [0, -36, -8]
t = rig.test()
import json, os
saved_path = fct.BASE_FILE
fct.BASE_FILE = "/tmp/_fcs_selftest_base.json"
json.dump(BASE, open(fct.BASE_FILE, "w"))
try:
    fcs.run_series(t, make_ask(rig, ["5", ""], []), 1, log=lambda *_: None)
    refused = False
except RuntimeError:
    refused = True
os.remove(fct.BASE_FILE)
fct.BASE_FILE = saved_path
check("weigert als stand >6 graad afwijkt van bewaarde sta-hoek", refused)

print("\n" + ("ALLES OK" if not FAILS else f"{len(FAILS)} MISLUKT: {FAILS}"))
sys.exit(1 if FAILS else 0)
