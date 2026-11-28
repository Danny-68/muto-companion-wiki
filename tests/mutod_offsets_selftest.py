#!/usr/bin/env python3
"""mutod_offsets_selftest.py -- offline: het lezen van de kalibratie-offsets (0x70) met een nep-STM32. Geen hardware."""
import struct
import sys
import threading

from mutod import protocol
from mutod.hal import MutoHAL, MutoHALError

fails = 0


def check(name, cond):
    global fails
    print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
    fails += 0 if cond else 1


def frame(addr, data, bad_checksum=False):
    length = len(data) + 8
    cs = (255 - ((length + protocol.DATA_RETURN + addr + sum(data)) % 256)) & 0xFF
    if bad_checksum:
        cs ^= 0x55
    return bytes([protocol.HEAD, protocol.DEVICE_ID, length, protocol.DATA_RETURN, addr, *data, cs, *protocol.TAIL])


class FakeSTM:
    def __init__(self, offsets, mode="ok"):
        self.offsets, self.mode, self.sent, self._resp = offsets, mode, [], b""

    def reset_input_buffer(self):
        pass

    def write(self, b):
        self.sent.append(bytes(b))
        sid = b[5]
        if self.mode == "silent":
            self._resp = b""
            return len(b)
        hi, lo = struct.pack(">h", self.offsets[sid])
        rid = sid + 1 if self.mode == "wrong_id" else sid
        self._resp = frame(protocol.SERVO_OFFSET, [rid, hi, lo], bad_checksum=self.mode == "bad")
        return len(b)

    def read(self, n):
        r, self._resp = self._resp[:n], b""
        return r


def make(fake):
    h = object.__new__(MutoHAL)
    h._ser, h._lock = fake, threading.Lock()
    return h


vals = {i: v for i, v in zip(range(1, 19), [0, 5, -5, 127, -128, 511, -511, 300, -300, 1, -1, 42, 0, 0, 7, -7, 256, -256])}
fake = FakeSTM(vals)
h = make(fake)
check("1 alle 18 offsets (positief, negatief, grenzen) correct gedecodeerd", {i: h.read_servo_offset(i) for i in range(1, 19)} == vals)
f = fake.sent[0]
check("2 verzoek is een LEES-frame voor adres 0x70 met servo-id als parameter (geen schrijfcommando)",
      f[3] == protocol.READ_CMD and f[4] == 0x70 and f[5] == 1 and all(x[3] == protocol.READ_CMD for x in fake.sent))
check("3 bytes identiek aan MutoLibCore.__read (som: 0x09 + mode + addr + param)", f[6] == (255 - (0x09 + 0x02 + 0x70 + 1) % 256))
for mode, label in (("silent", "geen antwoord"), ("bad", "foute checksum"), ("wrong_id", "antwoord voor andere servo")):
    try:
        make(FakeSTM(vals, mode)).read_servo_offset(3)
        check(f"4 {label} -> MutoHALError", False)
    except MutoHALError:
        check(f"4 {label} -> MutoHALError", True)
try:
    make(FakeSTM(vals)).read_servo_offset(19)
    check("5 ongeldige servo-id geweigerd", False)
except Exception:
    check("5 ongeldige servo-id geweigerd", True)
check("6 geen schrijfadres voor kalibratie in mutod (0x28 niet gebouwd)", not hasattr(MutoHAL, "calibrate") and "CALIBRATE =" not in open("/home/pi/mutod/protocol.py").read())
class InfoSTM(FakeSTM):
    def write(self, b):
        self.sent.append(bytes(b))
        self._resp = frame(b[4], [{0x07: 0x12, 0x01: 93}[b[4]]])
        return len(b)


fi = InfoSTM(vals)
info = make(fi).read_info()
check("7 read_info: versie en accu gelezen, alleen leesframes",
      info == {"firmware_version": 0x12, "battery_raw": 93} and [x[4] for x in fi.sent] == [0x07, 0x01] and all(x[3] == protocol.READ_CMD for x in fi.sent))
print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
sys.exit(1 if fails else 0)
