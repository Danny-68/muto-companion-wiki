#!/usr/bin/env python3
"""foot_contact_test.py -- eerste test van een voetcontact-schakelaar (21 nov 2026).

Linkervoorpoot (LF, servo's 16/17/18) met een microswitch op GPIO16 (pin 36,
active-low met pull-up: 0 = contact). De poot wordt omhoog gebracht en daarna
in kleine stapjes omlaag bewogen; zodra de schakelaar sluit stopt de poot.
Plaats je een kleine verhoging onder de poot, dan stopt hij eerder.

Bewust voorzichtig:
- Standaard DRY-RUN: er wordt niets verstuurd. Echt bewegen kan alleen met --go.
- Leest de ECHTE huidige hoeken uit robot.state (geen aangenomen stand) en
  weigert als de robot niet in de normale sta-houding staat.
- Omlaag gaat nooit voorbij de gemeten uitgangshoek (+ kleine --margin-stap).
  Voorbij de sta-hoek zou de poot de romp optillen i.p.v. contact te zoeken.
- Debounce: pas na 3 opeenvolgende "ingedrukt"-metingen stopt de poot.
- Tijdens wachten wordt de huidige doelhoek opnieuw gestuurd, zodat de
  mutod-deadman (0.6 s) de poot niet ongevraagd terugzet.
- stop_epoch uit robot.state wordt bewaakt: een "stop" (bv. spraak) breekt af.
- Faalt er iets (fout/Ctrl-C), dan gaat de poot rustig terug naar de gemeten
  uitgangshoek -- behalve bij een stop-opdracht (dan staan de benen al neer).

Gebruik:
  foot_contact_test.py                   dry-run: toont plan + leest de pin
  foot_contact_test.py --go --lift-only  poot alleen optillen en terugzetten
                                         (controleer eerst de OPTIL-richting!)
  foot_contact_test.py --go              omhoog -> omlaag tot contact -> omhoog
  foot_contact_test.py --go --cycles 3
"""
import argparse
import json
import socket
import subprocess
import sys
import time

HOST, PORT = "127.0.0.1", 8420
LEG = "LF"
SERVOS = (16, 17, 18)            # coxa, femur, tibia
GPIO_CHIP, GPIO_LINE = "gpiochip15", 16

# Optillen t.o.v. de sta-hoek: zelfde delta als de bewezen RF-test (femur -15,
# tibia +10). Linker- en rechterpoten hebben in robot.state dezelfde sta-hoeken
# (femur ~-35, tibia ~-20), dus dezelfde richting geldt.
LIFT_DELTA = (0, -15, +10)
STAND_FEMUR = (-45, -25)         # toegestaan bereik van de femur in sta-houding
STAND_TIBIA = (-30, -10)
STEP_COUNT = 15                  # stapjes van boven naar sta-hoek (~1 graad)
STEP_RUNTIME_MS = 60
STEP_PERIOD_S = 0.075            # stapperiode; pin wordt hierbinnen gepolld
POLL_S = 0.004
DEBOUNCE_N = 3
KEEPALIVE_S = 0.3
LIFT_RUNTIME_MS = 500
# De ORIGINELE sta-hoek wordt bewaard en daar gaat de poot naar terug. Telkens opnieuw
# meten en daar naartoe terugzetten laat de stand driften (uitlezing wijkt ~1 graad
# af van het commando: tibia ging in 5 runs van -19 naar -15).
BASE_FILE = "/home/pi/.foot_contact_base_LF.json"
MAX_DRIFT_DEG = 6


class StopRequested(Exception):
    pass


class FootContactTest:
    """Hardware-onafhankelijk: send/read_pin/get_state/sleep/clock worden
    geinjecteerd, zodat dezelfde logica offline getest kan worden."""

    def __init__(self, send, read_pin, get_state, sleep=time.sleep, clock=time.monotonic,
                 log=print, margin_steps=1, hold_s=1.5):
        self.send, self.read_pin, self.get_state = send, read_pin, get_state
        self.sleep, self.clock, self.log = sleep, clock, log
        self.margin_steps = margin_steps
        self.hold_s = hold_s
        self.base = None          # gemeten sta-hoeken [coxa, femur, tibia]
        self.up = None
        self.current = None       # laatst gestuurde doelhoek
        self.epoch0 = None

    # -- hulp ------------------------------------------------------------
    def _state(self):
        st = self.get_state()
        servos = st["servos"]
        angles = [servos[str(i)] for i in SERVOS]
        return angles, st.get("safety", {}).get("stop_epoch")

    def _check_stop(self):
        _, epoch = self._state()
        if epoch != self.epoch0:
            raise StopRequested("stop_epoch veranderd")

    def _move(self, angles, runtime_ms):
        self.current = [round(a) for a in angles]
        self.send(self.current, runtime_ms)

    def _wait(self, seconds):
        """Wacht en stuur de huidige doelhoek opnieuw tegen de deadman."""
        end = self.clock() + seconds
        while True:
            self._check_stop()
            left = end - self.clock()
            if left <= 0:
                return
            self.sleep(min(KEEPALIVE_S, left))
            if end - self.clock() > 0:
                self._move(self.current, 100)

    def _contact(self):
        """Gedebounced: DEBOUNCE_N opeenvolgende 0-metingen (0 = ingedrukt)."""
        for _ in range(DEBOUNCE_N):
            if self.read_pin() != 0:
                return False
            self.sleep(0.001)
        return True

    # -- plan ------------------------------------------------------------
    def prepare(self, saved_base=None):
        angles, self.epoch0 = self._state()
        if self.epoch0 is None:
            raise RuntimeError("mutod meldt geen stop_epoch -- herstart mutod")
        c, f, t = angles
        if not (STAND_FEMUR[0] <= f <= STAND_FEMUR[1] and STAND_TIBIA[0] <= t <= STAND_TIBIA[1]):
            raise RuntimeError(
                f"{LEG} staat niet in de normale sta-houding (femur={f}, tibia={t}); "
                f"verwacht femur {STAND_FEMUR}, tibia {STAND_TIBIA}. Niet bewegen.")
        self.base = list(angles)
        if saved_base is not None:
            if any(abs(a - b) > MAX_DRIFT_DEG for a, b in zip(angles, saved_base)):
                raise RuntimeError(
                    f"gemeten {LEG}-stand {list(angles)} wijkt >{MAX_DRIFT_DEG} graad af van de "
                    f"bewaarde sta-hoek {list(saved_base)}; niet bewegen, eerst uitzoeken")
            self.base = list(saved_base)
        self.up = [a + d for a, d in zip(self.base, LIFT_DELTA)]
        self.current = list(self.base)
        return self.base, self.up

    def path(self, s):
        """s=1 -> omhoog, s=0 -> sta-hoek, s<0 -> voorbij (alleen de marge)."""
        return [round(b + s * d) for b, d in zip(self.base, LIFT_DELTA)]

    def lift(self):
        self._move(self.up, LIFT_RUNTIME_MS)
        self._wait(LIFT_RUNTIME_MS / 1000 + 0.3)
        # Nu in de lucht: de schakelaar hoort los te zijn. Staat hij nog dicht,
        # dan klopt er iets niet (zit vast / verkeerde richting) -> niet doorgaan.
        if self.read_pin() == 0:
            raise RuntimeError("schakelaar blijft 'ingedrukt' terwijl de poot omhoog is -- niet doorgaan")

    def lift_trace(self, seconds=1.8):
        """Diagnose: til op en volg de pin + gemeten hoeken, ZONDER af te breken
        als de schakelaar dicht blijft. Geeft (pin-wissels, gemeten hoeken na afloop)."""
        self._move(self.up, LIFT_RUNTIME_MS)
        t0 = self.clock()
        next_ka = t0 + KEEPALIVE_S
        trace, prev = [], None
        while self.clock() - t0 < seconds:
            self._check_stop()
            v = self.read_pin()
            if v != prev:
                trace.append((round(self.clock() - t0, 2), v))
                prev = v
            if self.clock() >= next_ka:
                self._move(self.current, 100)
                next_ka += KEEPALIVE_S
            self.sleep(0.02)
        return trace, self._state()[0]

    def lower_until_contact(self):
        """Geeft dict: contact (bool), step, angles. Gaat nooit voorbij base + marge."""
        last_step = STEP_COUNT + self.margin_steps
        for k in range(1, last_step + 1):
            s = 1.0 - k / STEP_COUNT          # k=STEP_COUNT -> s=0 (sta-hoek); daarna negatief
            target = self.path(s)
            self._move(target, STEP_RUNTIME_MS)
            t_end = self.clock() + STEP_PERIOD_S
            while self.clock() < t_end:
                if self._contact():
                    return {"contact": True, "step": k, "angles": list(self.current)}
                self.sleep(POLL_S)
            self._check_stop()
        return {"contact": False, "step": last_step, "angles": list(self.current)}

    def run_cycle(self):
        self.lift()
        res = self.lower_until_contact()
        if res["contact"]:
            self.log(f"CONTACT bij stap {res['step']}/{STEP_COUNT}, hoeken {res['angles']} -- poot stopt")
            self._wait(self.hold_s)
        else:
            self.log(f"GEEN contact tot stap {res['step']} (hoeken {res['angles']}); "
                     "poot stopt op de grens, niet verder omlaag")
            self._wait(0.5)
        self._move(self.up, LIFT_RUNTIME_MS)
        self._wait(LIFT_RUNTIME_MS / 1000 + 0.3)
        return res

    def restore(self):
        """Terug naar de gemeten uitgangshoek, rustig."""
        if self.base is None:
            return
        self._move(self.base, 700)
        self.sleep(0.8)


# -- echte hardware -------------------------------------------------------
def _rpc(method):
    s = socket.create_connection((HOST, PORT), timeout=2)
    s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method}) + "\n").encode())
    data = b""
    while not data.endswith(b"\n"):
        chunk = s.recv(4096)
        if not chunk:
            break
        data += chunk
    s.close()
    return json.loads(data.decode())["result"]


def _op(op, **kw):
    s = socket.create_connection((HOST, PORT), timeout=2)
    s.sendall((json.dumps({"op": op, **kw}) + "\n").encode())
    resp = json.loads(s.recv(4096).decode())
    s.close()
    if not resp.get("ok"):
        raise RuntimeError(f"mutod weigerde {op}: {resp}")
    return resp


def make_pin_reader():
    try:
        import gpiod
        chip = gpiod.Chip(GPIO_CHIP)
        line = chip.get_line(GPIO_LINE)
        line.request(consumer="foot_contact_test", type=gpiod.LINE_REQ_DIR_IN,
                     flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)
        return line.get_value, (lambda: (line.release(), chip.close()))
    except Exception:
        def rd():
            r = subprocess.run(["gpioget", "--bias=pull-up", GPIO_CHIP, str(GPIO_LINE)],
                               capture_output=True, text=True)
            return int(r.stdout.strip())
        return rd, (lambda: None)


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--go", action="store_true", help="echt bewegen (anders dry-run)")
    ap.add_argument("--lift-only", action="store_true", help="alleen optillen + terugzetten")
    ap.add_argument("--cycles", type=int, default=1)
    ap.add_argument("--trace", action="store_true",
                    help="met --lift-only: volg pin + gemeten hoeken tijdens het optillen, breek niet af")
    args = ap.parse_args(argv)

    read_pin, close_pin = make_pin_reader()
    t = FootContactTest(
        send=lambda angles, rt: _op("move_leg", leg=LEG, angles=list(angles), runtime_ms=rt),
        read_pin=read_pin, get_state=lambda: _rpc("robot.state"))
    try:
        try:
            with open(BASE_FILE) as fh:
                saved = json.load(fh)
        except FileNotFoundError:
            saved = None
        base, up = t.prepare(saved)
        if saved is None and args.go:
            with open(BASE_FILE, "w") as fh:
                json.dump(base, fh)
            print(f"(eerste run: sta-hoek {base} bewaard in {BASE_FILE})")
        print(f"{LEG} sta-hoeken (coxa, femur, tibia): {base}"
              + ("  [bewaarde originele]" if saved is not None else "  [gemeten]"))
        print(f"{LEG} optil-doel:                              {up}")
        print(f"Pin GPIO16 nu: {read_pin()}  (0 = ingedrukt/contact, 1 = los)")
        if not args.go:
            print("\nDRY-RUN: niets verstuurd. Gebruik --go om echt te bewegen.")
            return 0
        aborted = False
        try:
            if args.lift_only and args.trace:
                trace, final = t.lift_trace()
                print(f"Pin-wissels tijdens optillen (tijd, waarde; 0=dicht 1=los): {trace}")
                print(f"Gemeten {LEG}-hoeken aan het eind: {final}  (sta-hoek was {base}, doel {up})")
            elif args.lift_only:
                t.lift()
                print("Poot is omhoog. Kijk: tilt hij op (niet de grond in)? Pin los =", read_pin())
                t._wait(2.0)
            else:
                for i in range(args.cycles):
                    print(f"--- cyclus {i + 1}/{args.cycles} ---")
                    t.run_cycle()
        except StopRequested as exc:
            aborted = True
            print(f"AFGEBROKEN: {exc} -- mutod heeft de benen al neergezet, geen extra commando's.")
        finally:
            if not aborted:
                print("Poot terug naar uitgangshoek...")
                t.restore()
        return 0
    finally:
        close_pin()


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except RuntimeError as exc:
        print(f"FOUT: {exc}")
        sys.exit(1)
