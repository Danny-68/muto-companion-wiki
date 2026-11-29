#!/usr/bin/env python3
"""leg_watcher.py -- laat bij STILSTAND loshangende poten zakken tot hun voetschakelaar sluit (oneffen ondergrond). 29 nov 2026.

    python3 leg_watcher.py                    # DRY-RUN: leest schakelaars + kanteling, toont wat hij zou doen, beweegt niets
    python3 leg_watcher.py --go --hold 25     # echt: aanpassen, vasthouden, na 25 s terug naar de sta-stand
    python3 leg_watcher.py --selftest         # offline: nagebootste ondergrond, geen hardware

Regels:
  - alleen poten waarvan de schakelaar STABIEL los is (>= OPEN_FRACTION van een venster) zakken, in stappen van STEP_MM;
  - een poot zakt nooit meer dan MAX_DOWN_MM en gaat nooit uit zichzelf omhoog (dus geen heen-en-weer);
  - staat alles, dan wordt alleen vastgehouden; opnieuw aanpassen pas als een poot REOPEN_S lang los blijft;
  - het gewijzigde commando wordt steeds herhaald (< 0,6 s): valt de watcher uit of komt er "stop" (stop_epoch), dan zet de
    mutod-deadman / stay_put vanzelf de standaard-stand terug;
  - wordt het lichaam meer dan TILT_LIMIT_DEG schever dan bij de start, dan stopt hij en gaat terug.
Beperking: een schakelaar meet contact, geen gewicht; een te vroeg sluitende schakelaar (RR: 12,6 mm) verbergt een zwevende voet.
Vereist vrije GPIO's (geen contactd/andere pootscripts tegelijk).
"""
import argparse
import itertools
import json
import socket
import sys
import time
from collections import deque

from contact_analysis import LEG_PINS, LEG_SERVOS
from leg_stance_adjust import angles_for

LEGS = ("RF", "RM", "RR", "LR", "LM", "LF")
BASE = [0, -36, -19]
STEP_MM = 2.0
MAX_DOWN_MM = 12.0
SAMPLE_S = 0.02
WINDOW_S = 0.4
OPEN_FRACTION = 0.8
ADJUST_PERIOD_S = 0.9        # na een stap eerst laten zakken en opnieuw meten
KEEPALIVE_S = 0.25
REOPEN_S = 2.0
TILT_PERIOD_S = 0.5
TILT_LIMIT_DEG = 4.0
RUNTIME_MS = 300
PRE_TOLERANCE_DEG = 4


class Abort(RuntimeError):
    pass


def pose_for(offset_mm):
    """Hoeken voor een voet die offset_mm LAGER staat dan de sta-stand."""
    return list(BASE) if offset_mm <= 0 else angles_for(BASE, -offset_mm)[0]


class Watcher:
    def __init__(self, read_switches, read_tilt, read_state, send, clock=time.monotonic, sleep=time.sleep, log=print):
        """read_switches() -> {poot: True als ingedrukt}; read_tilt() -> (roll, pitch); read_state() -> ({poot: hoeken}, stop_epoch);
        send(poot, hoeken, runtime_ms)."""
        self.read_switches, self.read_tilt, self.read_state, self.send = read_switches, read_tilt, read_state, send
        self.clock, self.sleep, self.log = clock, sleep, log
        self.offset = {l: 0.0 for l in LEGS}
        self.at_limit = set()
        self.history = deque()
        self.open_since = {l: None for l in LEGS}
        self.commands = 0
        self.epoch = None
        self.tilt0 = None

    def preflight(self):
        angles, self.epoch = self.read_state()
        if self.epoch is None:
            raise Abort("mutod meldt geen stop_epoch")
        for leg, a in angles.items():
            if any(abs(x - y) > PRE_TOLERANCE_DEG for x, y in zip(a, BASE)):
                raise Abort(f"{leg} staat niet in de sta-stand: {a} (verwacht ~{BASE}); niet bewegen")
        self.tilt0 = self.read_tilt()

    def open_fraction(self):
        if not self.history:
            return {l: 0.0 for l in LEGS}
        n = len(self.history)
        return {l: sum(1 for _, s in self.history if not s[l]) / n for l in LEGS}

    def plan(self, fraction):
        """Welke poten zouden nu een stap zakken?"""
        return [l for l in LEGS if fraction[l] >= OPEN_FRACTION and l not in self.at_limit]

    def _check_safety(self, now, tilt_due):
        if self.read_state()[1] != self.epoch:
            raise Abort("stop-opdracht ontvangen")
        if tilt_due:
            roll, pitch = self.read_tilt()
            if abs(roll - self.tilt0[0]) > TILT_LIMIT_DEG or abs(pitch - self.tilt0[1]) > TILT_LIMIT_DEG:
                raise Abort(f"kanteling veranderde te veel: roll {roll - self.tilt0[0]:+.1f}, pitch {pitch - self.tilt0[1]:+.1f} graden")

    def _keepalive(self):
        for leg in LEGS:
            if self.offset[leg] > 0:
                self.send(leg, pose_for(self.offset[leg]), RUNTIME_MS)
                self.commands += 1

    def run(self, hold_s):
        """Past aan en houdt vast gedurende hold_s seconden. -> dict met de eindstand. De aanroeper doet release()."""
        self.preflight()
        t0 = self.clock()
        next_adjust, next_keep, next_tilt = t0 + WINDOW_S, t0, t0
        adjusted_once = False
        while self.clock() - t0 < hold_s:
            now = self.clock()
            tilt_due = now >= next_tilt
            self._check_safety(now, tilt_due)
            if tilt_due:
                next_tilt = now + TILT_PERIOD_S
            sw = self.read_switches()
            self.history.append((now, sw))
            while self.history and now - self.history[0][0] > WINDOW_S:
                self.history.popleft()
            for leg in LEGS:
                if sw[leg]:
                    self.open_since[leg] = None
                elif self.open_since[leg] is None:
                    self.open_since[leg] = now
            if now >= next_adjust:
                fraction = self.open_fraction()
                todo = self.plan(fraction)
                if adjusted_once:       # na een rustige periode: alleen bij langdurig los opnieuw
                    todo = [l for l in todo if self.open_since[l] is not None and (now - self.open_since[l] >= REOPEN_S or self.offset[l] > 0)]
                for leg in todo:
                    new = min(self.offset[leg] + STEP_MM, MAX_DOWN_MM)
                    if new <= self.offset[leg]:
                        self.at_limit.add(leg)
                        self.log(f"  {leg}: grens van {MAX_DOWN_MM:.0f} mm bereikt, nog steeds los")
                        continue
                    self.offset[leg] = new
                    self.log(f"  t={now - t0:4.1f}s  {leg} los -> {new:.0f} mm lager {pose_for(new)}")
                    self.send(leg, pose_for(new), RUNTIME_MS)
                    self.commands += 1
                if not todo and all(fraction[l] < OPEN_FRACTION for l in LEGS if l not in self.at_limit):
                    adjusted_once = True
                next_adjust = now + ADJUST_PERIOD_S
            if now >= next_keep:
                self._keepalive()
                next_keep = now + KEEPALIVE_S
            self.sleep(SAMPLE_S)
        fraction = self.open_fraction()
        return {"offset_mm": dict(self.offset), "los": [l for l in LEGS if fraction[l] >= OPEN_FRACTION], "op_grens": sorted(self.at_limit),
                "tilt_start": self.tilt0, "tilt_eind": self.read_tilt(), "commandos": self.commands}

    def release(self):
        """Rustig terug naar de sta-stand (niet na een stop-opdracht: dan heeft mutod dat al gedaan)."""
        steps = 5
        start = dict(self.offset)
        for k in range(1, steps + 1):
            if self.read_state()[1] != self.epoch:
                return
            for leg in LEGS:
                if start[leg] > 0:
                    self.offset[leg] = start[leg] * (1 - k / steps)
                    self.send(leg, pose_for(self.offset[leg]), RUNTIME_MS)
            self.sleep(0.3)
        for leg in LEGS:
            if start[leg] > 0:
                self.send(leg, list(BASE), RUNTIME_MS)
        self.offset = {l: 0.0 for l in LEGS}


# ======================================================================================================
# Offline simulatie: stijf lichaam op zes voeten, elk met een eigen grondhoogte
# ======================================================================================================
FOOT_XY = {"RF": (155.4, 207.4), "RM": (229.2, 0.0), "RR": (155.4, -207.4), "LR": (-155.4, -207.4), "LM": (-229.2, 0.0), "LF": (-155.4, 207.4)}


def body_rest(ground, ext):
    """Laagste vlak z = a + b*x + c*y waarbij geen voet door de grond gaat (voethoogte = vlak - ext). -> (a, b, c).
    ground/ext in mm per poot; ext = hoe ver de voet onder het lichaam steekt."""
    best = None
    for trio in itertools.combinations(LEGS, 3):
        m = [[1.0, FOOT_XY[l][0], FOOT_XY[l][1]] for l in trio]
        r = [ground[l] + ext[l] for l in trio]
        det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
               + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
        if abs(det) < 1e-6:
            continue
        sol = []
        for col in range(3):
            mm = [row[:] for row in m]
            for i in range(3):
                mm[i][col] = r[i]
            d = (mm[0][0] * (mm[1][1] * mm[2][2] - mm[1][2] * mm[2][1]) - mm[0][1] * (mm[1][0] * mm[2][2] - mm[1][2] * mm[2][0])
                 + mm[0][2] * (mm[1][0] * mm[2][1] - mm[1][1] * mm[2][0]))
            sol.append(d / det)
        a, b, c = sol
        if all(a + b * FOOT_XY[l][0] + c * FOOT_XY[l][1] - ext[l] >= ground[l] - 1e-6 for l in LEGS):
            if best is None or a < best[0]:
                best = (a, b, c)
    return best


class SimRobot:
    """Rekent uit welke schakelaars sluiten bij de gestuurde standen. trigger[l] = mm boven de grond waarop de schakelaar sluit."""

    def __init__(self, ground, trigger=None, flicker=None, stop_at=None, tilt_jump_at=None):
        self.ground = {**{l: 0.0 for l in LEGS}, **ground}
        self.trigger = {**{l: 0.6 for l in LEGS}, **(trigger or {})}
        self.cmd = {l: list(BASE) for l in LEGS}
        self.t, self.sent, self.flicker, self.stop_at, self.tilt_jump_at = 0.0, [], flicker or {}, stop_at, tilt_jump_at
        self.n = 0

    def clock(self):
        return self.t

    def sleep(self, s):
        self.t += s

    def extension(self):
        from contact_analysis import foot_z
        return {l: 100.0 - (foot_z(self.cmd[l][1], self.cmd[l][2]) - foot_z(BASE[1], BASE[2])) for l in LEGS}

    def switches(self):
        self.n += 1
        a, b, c = body_rest(self.ground, self.extension())
        out = {}
        ext = self.extension()
        for l in LEGS:
            gap = a + b * FOOT_XY[l][0] + c * FOOT_XY[l][1] - ext[l] - self.ground[l]
            out[l] = gap <= self.trigger[l]
            if l in self.flicker and self.n % 10 < self.flicker[l]:
                out[l] = False
        return out

    def tilt(self):
        import math
        a, b, c = body_rest(self.ground, self.extension())
        roll, pitch = math.degrees(math.atan(b)), math.degrees(math.atan(c))
        if self.tilt_jump_at is not None and self.t >= self.tilt_jump_at:
            roll += 10.0
        return roll, pitch

    def state(self):
        return {l: list(v) for l, v in self.cmd.items()}, (1 if self.stop_at is not None and self.t >= self.stop_at else 0)

    def send(self, leg, angles, runtime_ms):
        self.cmd[leg] = list(angles)
        self.sent.append((self.t, leg, list(angles)))

    def watcher(self):
        return Watcher(self.switches, self.tilt, self.state, self.send, clock=self.clock, sleep=self.sleep, log=lambda *a: None)


def selftest():
    fails = 0

    def check(name, cond, info=""):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}" + ("" if cond else f"  {info}"))
        fails += 0 if cond else 1
    downs = [pose_for(k) for k in range(0, 13, 2)]
    zs = [angles_for(BASE, -k)[1] for k in range(2, 13, 2)]
    check("1 elke stap 2..12 mm geeft andere hoeken en een lagere voet (monotoon, afwijking < 1,5 mm)",
          len({tuple(p) for p in downs}) == len(downs) and all(zs[i + 1] < zs[i] for i in range(len(zs) - 1)) and all(abs(z + k) <= 1.5 for z, k in zip(zs, range(2, 13, 2))), f"{zs}")

    s = SimRobot({})
    r = s.watcher().run(8.0)
    check("2 vlakke grond: niets aanpassen, geen enkel commando", r["commandos"] == 0 and not r["los"] and all(v == 0 for v in r["offset_mm"].values()), str(r))

    s = SimRobot({"LR": -8.0})
    w = s.watcher()
    r = w.run(20.0)
    check("3 kuil van 8 mm onder LR: alleen LR zakt tot hij sluit", not r["los"] and 6 <= r["offset_mm"]["LR"] <= 10 and sum(v > 0 for v in r["offset_mm"].values()) == 1, str(r))

    s = SimRobot({"LR": -5.0, "RF": -5.0})
    r = s.watcher().run(20.0)
    check("4 tapijt-geval (LR en RF schuin tegenover elkaar 5 mm lager): beide sluiten, anderen onaangeroerd of klein", not r["los"] and max(r["offset_mm"].values()) <= 10, str(r))

    s = SimRobot({"LM": -30.0})
    r = s.watcher().run(25.0)
    check("5 kuil van 30 mm: LM stopt op de grens van 12 mm en wordt gemeld; niets zakt verder", r["offset_mm"]["LM"] == MAX_DOWN_MM and "LM" in r["op_grens"] and max(r["offset_mm"].values()) <= MAX_DOWN_MM, str(r))

    s = SimRobot({"LR": -8.0})
    w = s.watcher()
    w.run(20.0)
    gaps = [b[0] - a[0] for a, b in zip(s.sent, s.sent[1:])]
    check("6 deadman: tussen de commando's nooit meer dan 0,5 s zodra er iets is aangepast", gaps and max(gaps) <= 0.5, f"max {max(gaps) if gaps else None}")
    hist = [a for _, l, a in s.sent if l == "LR"]
    check("7 een poot gaat tijdens het aanpassen nooit omhoog", all(angles_back(hist[i + 1]) >= angles_back(hist[i]) - 1e-9 for i in range(len(hist) - 1)))
    w.release()
    check("8 loslaten: LR terug op de sta-stand", s.cmd["LR"] == BASE)

    s = SimRobot({"LR": -8.0}, stop_at=3.0)
    w = s.watcher()
    try:
        w.run(20.0); check("9 stop-opdracht breekt af", False)
    except Abort:
        n_after = [x for x in s.sent if x[0] > 3.0 + 0.05]
        check("9 stop-opdracht breekt meteen af, geen commando's meer", not n_after)
    n0 = len(s.sent); w.release()
    check("10 na een stop doet release() niets", len(s.sent) == n0)

    s = SimRobot({"LR": -8.0}, tilt_jump_at=3.0)
    try:
        s.watcher().run(20.0); check("11 kantelbewaking", False)
    except Abort as exc:
        check("11 plotselinge kanteling > 4 graden -> afbreken", "kanteling" in str(exc))

    s = SimRobot({}, flicker={"RF": 5})          # 50 % van de tijd 'los' = onrustig, niet stabiel los
    r = s.watcher().run(10.0)
    check("12 flikkerende schakelaar (50 % los) leidt niet tot aanpassen", r["offset_mm"]["RF"] == 0, str(r))

    s = SimRobot({"RR": -6.0}, trigger={"RR": 12.6})
    r = s.watcher().run(10.0)
    check("13 BEPERKING: te vroeg sluitende RR meldt contact, wordt niet aangepast", r["offset_mm"]["RR"] == 0, str(r))

    s = SimRobot({})
    s.cmd["LF"] = [0, -50, -19]
    try:
        s.watcher().run(5.0); check("14 niet in sta-stand -> weigeren", False)
    except Abort:
        check("14 poot niet in de sta-stand -> niets sturen", s.sent == [])
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


def angles_back(angles):
    """Hoeveel mm de voet onder de sta-stand staat (voor de test)."""
    from contact_analysis import foot_z
    return foot_z(BASE[1], BASE[2]) - foot_z(angles[1], angles[2])


# ======================================================================================================
def real_io():
    import foot_contact_legs as f
    pins = [LEG_PINS[l] for l in LEGS]
    rd, close = f.make_reader(pins)

    def op(msg):
        with socket.create_connection(("127.0.0.1", 8420), timeout=3) as s:
            s.sendall((json.dumps(msg) + "\n").encode())
            return json.loads(s.makefile("rb").readline())

    def switches():
        v = rd(pins)
        return {l: v[LEG_PINS[l]] == 0 for l in LEGS}

    def tilt():
        a = op({"op": "read_attitude"})
        if not a.get("ok"):
            raise Abort(f"kanteling lezen mislukt: {a}")
        return a["roll_deg"], a["pitch_deg"]

    def state():
        r = op({"jsonrpc": "2.0", "id": 1, "method": "robot.state"})["result"]
        if r["loop"]["age_s"] is None or r["loop"]["age_s"] > 1.5:
            raise Abort("servo-uitlezing is verouderd (verbinding weg?)")
        ang = {l: [r["servos"][str(i)] for i in LEG_SERVOS[l]] for l in LEGS}
        return ang, r["safety"].get("stop_epoch")

    def send(leg, angles, runtime_ms):
        r = op({"op": "move_leg", "leg": leg, "angles": angles, "runtime_ms": runtime_ms})
        if not r.get("ok"):
            raise Abort(f"move_leg geweigerd: {r}")
    return switches, tilt, state, send, close


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--go", action="store_true", help="echt aanpassen (default: dry-run)")
    ap.add_argument("--hold", type=float, default=25.0, help="seconden aanpassen + vasthouden (max 120)")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    switches, tilt, state, send, close = real_io()
    try:
        w = Watcher(switches, tilt, state, send)
        if not args.go:
            w.preflight()
            t_end = time.monotonic() + 3.0
            while time.monotonic() < t_end:
                w.history.append((time.monotonic(), switches()))
                time.sleep(SAMPLE_S)
            fr = w.open_fraction()
            print("deel van de tijd LOS (3 s): " + "  ".join(f"{l} {100 * fr[l]:.0f}%" for l in LEGS))
            print(f"kanteling: roll {w.tilt0[0]:+.2f}, pitch {w.tilt0[1]:+.2f} graden")
            print(f"DRY-RUN: niets bewogen. Zou nu laten zakken (stap {STEP_MM:.0f} mm, max {MAX_DOWN_MM:.0f} mm): {w.plan(fr) or 'geen'}")
            return 0
        try:
            res = w.run(min(args.hold, 120.0))
            print("\n=== resultaat ===")
            print("lager gezet (mm): " + "  ".join(f"{l} {v:.0f}" for l, v in res["offset_mm"].items()))
            print(f"nog los: {res['los'] or 'geen'}   op de grens: {res['op_grens'] or 'geen'}")
            print("kanteling start roll %.2f pitch %.2f -> eind roll %.2f pitch %.2f" % (*res["tilt_start"], *res["tilt_eind"]))
            ang, _ = state()
            print("hoeken tijdens vasthouden:", {l: ang[l] for l in LEGS if res["offset_mm"][l] > 0} or "geen poot aangepast")
        except Abort as exc:
            print(f"AFGEBROKEN: {exc}")
            return 1
        finally:
            try:
                w.release()
                print("terug op de sta-stand")
            except Exception as exc:
                print(f"loslaten mislukt ({exc}); de mutod-deadman zet de standaardstand terug")
    except Abort as exc:
        print(f"AFGEBROKEN: {exc}")
        return 1
    finally:
        close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
