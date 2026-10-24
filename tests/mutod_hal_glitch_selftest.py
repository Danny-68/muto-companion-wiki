#!/usr/bin/env python3
"""mutod_hal_glitch_selftest.py -- offline: een weggetrokken seriele kabel mag nooit een kale exception geven.

Geen hardware, geen mutod: MutoHAL krijgt een nep-seriepoort die op elk punt faalt zoals een losgetrokken USB-adapter
(echt incident 24 okt 2026: termios.error(5) uit reset_input_buffer). Verwacht overal MutoHALError.

    cd /home/pi && python3 mutod_hal_glitch_selftest.py
"""
import sys
import termios
import threading

import serial

from mutod.hal import MutoHAL, MutoHALError

failures = 0


def check(name, cond):
    global failures
    print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
    failures += 0 if cond else 1


class BadSerial:
    """Nep-poort: de genoemde operatie gooit `exc`; de rest doet niets."""

    def __init__(self, fail_on, exc):
        self.fail_on, self.exc = fail_on, exc

    def _maybe(self, op):
        if op == self.fail_on:
            raise self.exc

    def reset_input_buffer(self):
        self._maybe("reset")

    def write(self, data):
        self._maybe("write")
        return len(data)

    def read(self, n):
        self._maybe("read")
        return b""


def make(fail_on, exc):
    hal = object.__new__(MutoHAL)           # __init__ opent een echte poort: overslaan
    hal._ser, hal._lock = BadSerial(fail_on, exc), threading.Lock()
    return hal


cases = [("termios.error(5) in reset_input_buffer (het echte incident)", "reset", termios.error(5, "Input/output error")),
         ("termios.error bij write", "write", termios.error(5, "Input/output error")),
         ("OSError(5) bij read", "read", OSError(5, "Input/output error")),
         ("SerialException bij write", "write", serial.SerialException("device disconnected"))]
for name, op, exc in cases:
    for label, call in (("read_all_angles", lambda h: h.read_all_angles()), ("stay_put", lambda h: h.stay_put())):
        writes_only = label == "stay_put"    # stay_put schrijft alleen: leest/reset de poort niet, dus daar geen fout verwacht
        expect_error = not (writes_only and op in ("read", "reset"))
        try:
            call(make(op, exc))
            ok = not expect_error
        except MutoHALError:
            ok = expect_error
        except Exception as e:
            print("   kale exception:", type(e).__name__, e)
            ok = False
        check(f"{label}: {name} -> MutoHALError", ok)

print(f"\n{'ALLES OK' if failures == 0 else f'{failures} FOUT(EN)'}")
sys.exit(1 if failures else 0)
