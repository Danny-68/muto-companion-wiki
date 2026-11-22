#!/usr/bin/env python3
"""Offline test voor foot_contact_loop.py (nep-poot, nep-voorwerpen, nep-klok). Geen hardware."""
import sys

import foot_contact_loop as fcl
import foot_contact_series as fcs
import foot_contact_test as fct

fct.STEP_PERIOD_S = 0.25          # zoals de echte standaard
fct.STEP_RUNTIME_MS = 250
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
        self.block_mm = 0.0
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
        return 0 if fcs.foot_z(self.cmd) <= self.z0 + self.block_mm + 1e-6 else 1

    def get_state(self):
        return {"servos": {str(i): v for i, v in zip(fct.SERVOS, self.cmd)},
                "safety": {"stop_epoch": self.epoch}}

    def test(self):
        return fct.FootContactTest(self.send, self.read_pin, self.get_state, sleep=self.sleep,
                                   clock=self.clock, log=lambda *_: None)


import json, os
_saved = fct.BASE_FILE
fct.BASE_FILE = "/tmp/_fcl_selftest_base.json"
json.dump(BASE, open(fct.BASE_FILE, "w"))
quiet = lambda *_: None

# 1. 10 cycli met wisselende diktes
blocks = [0, 10, 20, 30, 5, 15, 25, 35, 8, 18]
rig = Rig()
t = rig.test()
written = []
rows = fcl.run_loop(t, 10, 3.0, 3.0, writer=written.append, log=quiet,
                    on_cycle_start=lambda i: setattr(rig, "block_mm", float(blocks[i - 1])))
check("10 cycli uitgevoerd + gelogd", len(rows) == 10 and len(written) == 10)
check("elke cyclus raakte het voorwerp", all(r["contact"] for r in rows))
errs = [abs(r["est_height_mm"] - b) for r, b in zip(rows, blocks)]
check("geschatte hoogte binnen ~1 stap (3.6 mm) van de echte dikte", max(errs) <= 3.6, str(errs))
order = sorted(range(10), key=lambda i: blocks[i])
steps = [rows[i]["step"] for i in order]
check("dikker voorwerp = eerder gestopt (monotoon niet-stijgend)", all(a >= b for a, b in zip(steps, steps[1:])), str(steps))
check("na elke cyclus weer omhoog (laatste commando = optil-doel)", rig.sent[-1][1] == t.up)

# 2. nooit buiten het toegestane bereik
fem = [a[1] for _, a, _ in rig.sent]
tib = [a[2] for _, a, _ in rig.sent]
check("femur nooit voorbij sta-hoek+1", max(fem) <= BASE[1] + 1, str(max(fem)))
check("nooit hoger dan optil-doel", min(fem) >= t.up[1] and max(tib) <= t.up[2])

# 3. na contact wordt niet verder omlaag gestuurd: tussen contactstap en optillen alleen vasthouden
rig = Rig()
t = rig.test()
rig.block_mm = 20.0
rows = fcl.run_loop(t, 1, 3.0, 3.0, log=quiet)
contact_angle = rows[0]["cmd_angles"]
idx = next(i for i, (_, a, rt) in enumerate(rig.sent) if a == contact_angle and rt == fct.STEP_RUNTIME_MS)
after = [a for _, a, rt in rig.sent[idx + 1:-1]]        # alles na de contactstap, vóór het laatste optillen
deepest_after = max(a[1] for a in after) if after else None
check("na contact nooit dieper (femur) dan de contacthoek", deepest_after is None or deepest_after <= contact_angle[1],
      f"{deepest_after} vs {contact_angle[1]}")

# 4. langzaam: afdaling zonder voorwerp duurt >= ~3.5 s (15 stappen x 0.25 s)
rig = Rig()
t = rig.test()
rows = fcl.run_loop(t, 1, 0.0, 0.0, log=quiet)
lows = [s for s in rig.sent if s[2] == fct.STEP_RUNTIME_MS]
dur = lows[-1][0] - lows[0][0]
check("afdaling is langzaam (>= 3.3 s voor 15 stappen)", dur >= 3.3, f"{dur:.2f}s")

# 5. deadman-keepalive: nooit > 0.55 s zonder commando, ook tijdens pauze en vasthouden
rig = Rig()
t = rig.test()
fcl.run_loop(t, 3, 3.0, 3.0, log=quiet, on_cycle_start=lambda i: setattr(rig, "block_mm", 10.0 * i))
times = [s[0] for s in rig.sent]
gaps = [b - a for a, b in zip(times, times[1:])]
check("deadman-keepalive: max gat < 0.55 s", max(gaps) < 0.55, f"{max(gaps):.2f}s")

# 6. schakelaar bovenaan dicht -> wacht, geeft op na timeout, stuurt NIET omlaag
rig = Rig()
t = rig.test()
rig.block_mm = 60.0              # hoger dan de optilhoogte: pin dicht, ook bovenaan
try:
    fcl.run_loop(t, 1, 0.0, 0.0, log=quiet)
    ok = False
except RuntimeError:
    ok = True
check("pin dicht bovenaan -> RuntimeError", ok)
check("geen omlaag-commando's verstuurd", not any(s[2] == fct.STEP_RUNTIME_MS for s in rig.sent))

# 7. stop_epoch midden in de reeks -> afbreken, daarna geen commando's meer
rig = Rig()
t = rig.test()
rig.stop_after_sends = 25
try:
    fcl.run_loop(t, 3, 3.0, 3.0, log=quiet)
    stopped = False
except fct.StopRequested:
    stopped = True
n = len(rig.sent)
check("stop_epoch -> StopRequested", stopped)
check("na de stop hooguit 1 extra commando", n <= 26, str(n))

# 8. weigert bij te grote afwijking van bewaarde sta-hoek
rig = Rig()
rig.cmd = [0, -36, -8]
t = rig.test()
try:
    fcl.run_loop(t, 1, 0.0, 0.0, log=quiet)
    refused = False
except RuntimeError:
    refused = True
check("weigert als stand >6 graad afwijkt", refused)

os.remove(fct.BASE_FILE)
fct.BASE_FILE = _saved
print("\n" + ("ALLES OK" if not FAILS else f"{len(FAILS)} MISLUKT: {FAILS}"))
sys.exit(1 if FAILS else 0)
