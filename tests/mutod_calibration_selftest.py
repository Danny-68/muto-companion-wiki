#!/usr/bin/env python3
"""mutod_calibration_selftest.py -- offline: de beveiligingsregels en het frame voor het schrijven van de gewrichtskalibratie.
Geen hardware, geen mutod: een nep-STM32 met 'zet de waarde' of 'tel erbij op'-gedrag.   cd /home/pi && python3 mutod_calibration_selftest.py"""
import json
import os
import sys
import tempfile
import threading

from mutod import calibration as cal
from mutod import protocol
from mutod.hal import MutoHAL

fails = 0


def check(name, cond):
    global fails
    print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
    fails += 0 if cond else 1


BACKUP = {1: 0, 13: -36, 14: -31, 15: -75, **{i: i for i in range(2, 13)}, 16: -23, 17: 68, 18: 11}


class FakeHal:
    def __init__(self, mode="set"):
        self.values, self.mode, self.writes = dict(BACKUP), mode, []

    def read_servo_offset(self, sid):
        return self.values[sid]

    def write_servo_offset(self, sid, value):
        self.writes.append((sid, value))
        self.values[sid] = value if self.mode == "set" else self.values[sid] + value


def run(hal, sid, value, expect, confirm=cal.CONFIRM_WORD):
    return cal.apply_offset(hal, sid, value, expect, confirm, backup=BACKUP, sleep=lambda s: None)


def refused(name, hal, *a, **kw):
    try:
        run(hal, *a, **kw)
        check(name + " -> geweigerd", False)
    except ValueError:
        check(name + " -> geweigerd, niets geschreven", hal.writes == [])


r = run(FakeHal(), 15, -55, -75)
check("1 geldige kleine stap (+20) wordt geschreven en teruggelezen", r["ok"] and r["before"] == -75 and r["after"] == -55 and r["backup"] == -75)
refused("2 zonder bevestigingswoord", FakeHal(), 15, -55, -75, confirm=None)
refused("3 verkeerd bevestigingswoord", FakeHal(), 15, -55, -75, confirm="ja")
refused("4 niet-toegestane servo (17)", FakeHal(), 17, 70, 68)
refused("5 verwachte waarde klopt niet", FakeHal(), 15, -60, -70)
refused("6 stap groter dan 25", FakeHal(), 15, -45, -75)
h = FakeHal(); h.values[15] = 20
refused("7 meer dan 100 van de back-up (stap zelf klein)", h, 15, 30, 20)
refused("8 buiten -511..511", FakeHal(), 15, 600, -75)
refused("9 geen geheel getal", FakeHal(), 15, -55.5, -75)
refused("10 boolean als waarde", FakeHal(), 1, True, 0)
h = FakeHal(); h.values[15] = 10
r = run(h, 15, -75, 10)
check("11 terugzetten naar de back-upwaarde mag altijd (stap 85)", r["ok"] and h.values[15] == -75)

# 'tel erbij op'-gedrag: de uitlezing wijkt af -> ok False, precies EEN schrijfactie; herstel via proefservo met back-up 0
h = FakeHal(mode="add")
r1 = run(h, 1, 5, 0)
r2 = run(h, 1, 5, 5)
check("12 proef op servo 1 onderscheidt 'zetten' van 'optellen': tweede keer 5 geeft 10, ok False", r1["ok"] and not r2["ok"] and r2["after"] == 10 and len(h.writes) == 2)
r3 = run(h, 1, -10, 10)
check("13 bij optellen is servo 1 met -10 terug op 0", h.values[1] == 0 and r3["after"] == 0)
h = FakeHal(mode="set")
run(h, 1, 5, 0); r2 = run(h, 1, 5, 5)
check("14 bij 'zetten' blijft de tweede keer 5", r2["ok"] and h.values[1] == 5)

# back-up laden: oudste, volledig
d = tempfile.mkdtemp()
try:
    cal.load_backup(os.path.join(d, "stm32_backup_*.json")); check("15 zonder back-up wordt niets geschreven", False)
except ValueError:
    check("15 zonder back-up wordt niets geschreven", True)
json.dump({"servo_offsets_raw": {str(k): v for k, v in BACKUP.items()}}, open(os.path.join(d, "stm32_backup_20260101.json"), "w"))
json.dump({"servo_offsets_raw": {str(k): 0 for k in range(1, 19)}}, open(os.path.join(d, "stm32_backup_20270101.json"), "w"))
check("16 de OUDSTE back-up geldt als origineel", cal.load_backup(os.path.join(d, "stm32_backup_*.json")) == BACKUP)
json.dump({"servo_offsets_raw": {"1": 0}}, open(os.path.join(d, "stm32_backup_20250101.json"), "w"))
try:
    cal.load_backup(os.path.join(d, "stm32_backup_*.json")); check("17 onvolledige back-up geweigerd", False)
except ValueError:
    check("17 onvolledige back-up geweigerd", True)
real = cal.load_backup()
check("18 de echte back-up op deze Pi is volledig en heeft de bekende LM-waarden", [real[13], real[14], real[15], real[1]] == [-36, -31, -75, 0])


# frame
class Ser:
    def __init__(self):
        self.sent = []

    def write(self, b):
        self.sent.append(bytes(b))


hal = object.__new__(MutoHAL)
hal._ser, hal._lock = Ser(), threading.Lock()
hal.write_servo_offset(15, -75)
f = hal._ser.sent[0]
check("19 frame: schrijfadres 0x28, data [15, 0xFF, 0xB5] (big-endian -75)", f[3] == protocol.WRITE_CMD and f[4] == 0x28 and list(f[5:8]) == [15, 0xFF, 0xB5])
print("frames-hex " + " ".join(x.hex() for x in (f,)))
print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
sys.exit(1 if fails else 0)
