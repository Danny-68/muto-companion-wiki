#!/usr/bin/env python3
"""servo_calibrate.py -- proeven en instellen van de gewrichtskalibratie via mutod (alle regels in mutod/calibration.py).

    python3 servo_calibrate.py status                 # alleen lezen: vergelijkt met de back-up
    python3 servo_calibrate.py probe-semantics        # DRY-RUN; --go: op servo 1 (RF coxa, back-up 0) vaststellen of het commando
                                                      # de waarde ZET of erbij OPTELT, en terugzetten
    python3 servo_calibrate.py probe-effect           # DRY-RUN; --go: LM-tibia (servo 15) +20, hoeken meten, terugzetten
    python3 servo_calibrate.py restore                # DRY-RUN; --go: alle toegestane servo's terug naar de back-up
    python3 servo_calibrate.py --selftest             # offline

Niets wordt geschreven zonder --go. Bij elke onverwachte uitlezing stopt het programma meteen en meldt het de stand.
"""
import argparse
import json
import socket
import sys
import time

from mutod import calibration as cal

PROBE_SERVO, PROBE_VALUE = 1, 5
EFFECT_SERVO, EFFECT_DELTA = 15, 20
LM = (13, 14, 15)
LM_PIN = 26
# Trappen naar de goedgekeurde stand (kijktest 28 nov: commando femur +3, tibia +7 graden; schaal volgens de bibliotheek
# ~11,4 eenheden per graad => tibia +80, femur +34). Waarden zijn OPGETELD bij de back-up (dus herhalen stapelt niet).
LM_STAGES = {"A": {14: 11, 15: 25}, "B": {14: 22, 15: 50}, "C": {14: 32, 15: 75}, "D": {14: 34, 15: 80}}


def mutod_op(msg, timeout=15):
    with socket.create_connection(("127.0.0.1", 8420), timeout=timeout) as s:
        s.sendall((json.dumps(msg) + "\n").encode())
        return json.loads(s.makefile("rb").readline())


class Abort(RuntimeError):
    pass


class Tool:
    def __init__(self, op=mutod_op, backup=None, sleep=time.sleep, log=print):
        self.op, self.sleep, self.log = op, sleep, log
        self.backup = backup if backup is not None else cal.load_backup()

    def offsets(self):
        r = self.op({"op": "read_offsets"})
        if not r.get("ok"):
            raise Abort(f"offsets lezen mislukt: {r}")
        return {int(k): v for k, v in r["offsets"].items()}

    def differences(self):
        return {s: v for s, v in self.offsets().items() if v != self.backup[s]}

    def angles(self, ids=LM):
        r = self.op({"jsonrpc": "2.0", "id": 1, "method": "robot.state"})["result"]
        return [r["servos"][str(i)] for i in ids]

    def write(self, sid, value, expect):
        r = self.op({"op": "calibrate_offset", "servo_id": sid, "value": value, "expect": expect, "confirm": cal.CONFIRM_WORD})
        if "after" not in r:
            raise Abort(f"schrijven geweigerd: {r.get('error', r)}")
        self.log(f"  servo {sid}: {r['before']} -> gevraagd {r['requested']}, uitgelezen {r['after']}")
        return r

    def preflight(self):
        d = self.differences()
        if d:
            raise Abort(f"kalibratie wijkt al af van de back-up: {d} -- eerst 'restore'")

    # -- proef 1: zet het commando de waarde, of telt het op? -----------------------------------------
    def probe_semantics(self):
        self.preflight()
        orig = self.backup[PROBE_SERVO]
        assert orig == 0, "de proefservo moet back-up 0 hebben"
        r1 = self.write(PROBE_SERVO, PROBE_VALUE, 0)
        if r1["after"] != PROBE_VALUE:
            raise Abort(f"eerste schrijfactie: verwacht {PROBE_VALUE}, uitgelezen {r1['after']} -- gestopt, stand: {self.differences()}")
        r2 = self.write(PROBE_SERVO, PROBE_VALUE, PROBE_VALUE)
        if r2["after"] == PROBE_VALUE:
            kind, back = "ZET (absolute waarde)", self.write(PROBE_SERVO, 0, PROBE_VALUE)
        elif r2["after"] == 2 * PROBE_VALUE:
            kind, back = "TELT OP", self.write(PROBE_SERVO, -2 * PROBE_VALUE, 2 * PROBE_VALUE)
        else:
            raise Abort(f"onbekend gedrag: tweede keer uitgelezen {r2['after']} -- gestopt, stand: {self.differences()}")
        d = self.differences()
        if back["after"] != 0 or d:
            raise Abort(f"terugzetten niet gelukt: verschillen met back-up {d}")
        self.log(f"\nUITKOMST: het commando {kind}. Alles staat weer gelijk aan de back-up.")
        return kind

    # -- proef 2: richting en schaal op de LM-tibia ---------------------------------------------------
    def stance(self, angles):
        for _ in range(6):                                   # even herhalen zodat de servo het commando zeker krijgt
            r = self.op({"op": "move_leg", "leg": "LM", "angles": angles, "runtime_ms": 200})
            if not r.get("ok"):
                raise Abort(f"move_leg geweigerd: {r}")
            self.sleep(0.3)
        self.sleep(1.5)                                      # deadman laten verlopen (kalibreren kan alleen bij stilstand)

    def probe_effect(self):
        self.preflight()
        orig = self.backup[EFFECT_SERVO]
        stance = [0, -36, -19]
        before = self.angles()
        if any(abs(a - b) > 4 for a, b in zip(before, stance)):
            raise Abort(f"LM staat niet in de sta-stand: {before}")
        rows = [("voor (back-up)", before)]
        try:
            self.write(EFFECT_SERVO, orig + EFFECT_DELTA, orig)
            self.sleep(1.5)
            rows.append(("na schrijven, geen commando", self.angles()))
            self.stance(stance)
            rows.append(("na opnieuw sturen van de sta-stand", self.angles()))
            self.log("  KIJK NU: de linkermiddenvoet (8 s)...")
            self.sleep(8.0)
        finally:
            cur = self.offsets()[EFFECT_SERVO]
            if cur != orig:
                self.write(EFFECT_SERVO, orig, cur)
        self.sleep(1.5)
        self.stance(stance)
        rows.append(("teruggezet + sta-stand", self.angles()))
        d = self.differences()
        self.log(f"\n{'stap':40s} LM [coxa, femur, tibia]   (offset servo {EFFECT_SERVO}: {orig} -> {orig + EFFECT_DELTA} -> {orig})")
        for name, a in rows:
            self.log(f"{name:40s} {a}")
        if d:
            raise Abort(f"LET OP: nog verschillen met de back-up: {d}")
        self.log("Alles staat weer gelijk aan de back-up.")
        return rows

    # -- LM in trappen instellen (blijft staan tot 'restore') ------------------------------------------
    def lm_stage(self, stage, probe=None):
        """probe() -> dict met meetwaarden (schakelaar, kanteling) voor en na; alleen informatief."""
        d = self.differences()
        foreign = {k: v for k, v in d.items() if k not in (14, 15)}
        if foreign:
            raise Abort(f"onverwachte verschillen met de back-up: {foreign}")
        target = {sid: self.backup[sid] + delta for sid, delta in LM_STAGES[stage].items()}
        stance = [0, -36, -19]
        before = self.angles()
        if any(abs(a - b) > 4 for a, b in zip(before, stance)):
            raise Abort(f"LM staat niet in de sta-stand: {before}")
        m0 = probe() if probe else None
        cur = self.offsets()
        # om en om (femur, tibia) in stappen van hoogstens MAX_STEP, zodat de voethoogte steeds ongeveer gelijk blijft
        while any(cur[s_] != target[s_] for s_ in (14, 15)):
            for sid in (14, 15):
                if cur[sid] != target[sid]:
                    step = max(-cal.MAX_STEP, min(cal.MAX_STEP, target[sid] - cur[sid]))
                    r = self.write(sid, cur[sid] + step, cur[sid])
                    if not r["ok"]:
                        raise Abort(f"uitlezing klopt niet bij servo {sid}: {r}")
                    cur[sid] = r["after"]
        self.stance(stance)
        after = self.angles()
        m1 = probe() if probe else None
        got = {k: v for k, v in self.differences().items()}
        if got != {k: v for k, v in target.items() if v != self.backup[k]}:
            raise Abort(f"eindstand klopt niet: {got}, doel {target}")
        self.log(f"\nTRAP {stage}: femur {self.backup[14]} -> {target[14]}, tibia {self.backup[15]} -> {target[15]} (blijft staan)")
        self.log(f"LM-hoeken voor {before}, na {after}")
        if m0 is not None:
            self.log(f"meting voor: {m0}\nmeting na:   {m1}")
        return target

    def restore(self):
        d = {s: v for s, v in self.differences().items()}
        foreign = {s: v for s, v in d.items() if s not in cal.ALLOWED_SERVOS}
        if foreign:
            raise Abort(f"servo's buiten de toegestane lijst wijken af: {foreign} -- niet automatisch hersteld")
        for sid, cur in d.items():
            self.write(sid, self.backup[sid], cur)
        left = self.differences()
        if left:
            raise Abort(f"nog verschillen: {left}")
        self.log("Alles gelijk aan de back-up.")


# ======================================================================================================
def selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    from mutod_calibration_selftest_helpers import FakeMutod, BACKUP
    quiet = lambda *a: None
    for mode, expected in (("set", "ZET (absolute waarde)"), ("add", "TELT OP")):
        m = FakeMutod(mode)
        t = Tool(op=m.op, backup=BACKUP, sleep=lambda s: None, log=quiet)
        kind = t.probe_semantics()
        check(f"1 {mode}-gedrag herkend als '{expected}' en alles terug op de back-up", kind == expected and m.values == BACKUP)
    m = FakeMutod("weird")
    t = Tool(op=m.op, backup=BACKUP, sleep=lambda s: None, log=quiet)
    try:
        t.probe_semantics(); check("2 onbekend gedrag -> stoppen", False)
    except Abort:
        check("2 onbekend gedrag -> stoppen na hoogstens 2 schrijfacties op servo 1", len(m.writes) <= 2 and all(w[0] == 1 for w in m.writes))
    m = FakeMutod("set"); m.values[15] = -60
    try:
        Tool(op=m.op, backup=BACKUP, sleep=lambda s: None, log=quiet).probe_semantics(); check("3 afwijking vooraf -> niets doen", False)
    except Abort:
        check("3 afwijking van de back-up vooraf -> niets schrijven", m.writes == [])
    m = FakeMutod("set")
    t = Tool(op=m.op, backup=BACKUP, sleep=lambda s: None, log=quiet)
    rows = t.probe_effect()
    check("4 effectproef: +20 geschreven en teruggezet, 4 metingen, alleen servo 15",
          m.values == BACKUP and [w[0] for w in m.writes] == [15, 15] and m.writes[0][1] == -55 and len(rows) == 4)
    m = FakeMutod("set", fail_move=True)
    try:
        Tool(op=m.op, backup=BACKUP, sleep=lambda s: None, log=quiet).probe_effect(); check("5 fout halverwege -> terugzetten", False)
    except Abort:
        check("5 fout halverwege de effectproef -> offset toch teruggezet", m.values == BACKUP)
    m = FakeMutod("set"); m.values[14] = -20; m.values[13] = -30
    Tool(op=m.op, backup=BACKUP, sleep=lambda s: None, log=quiet).restore()
    check("6 restore zet de afwijkende toegestane servo's terug", m.values == BACKUP)
    m = FakeMutod("set"); m.values[17] = 0
    try:
        Tool(op=m.op, backup=BACKUP, sleep=lambda s: None, log=quiet).restore(); check("7 vreemde afwijking niet automatisch herstellen", False)
    except Abort:
        check("7 afwijking buiten de lijst: melden, niets schrijven", m.writes == [])
    m = FakeMutod("set")
    t = Tool(op=m.op, backup=BACKUP, sleep=lambda s: None, log=quiet)
    t.lm_stage("A")
    check("8 trap A: alleen femur +11 en tibia +25 t.o.v. back-up", m.values[14] == -20 and m.values[15] == -50 and all(m.values[i] == BACKUP[i] for i in BACKUP if i not in (14, 15)))
    t.lm_stage("C")
    check("9 trap C vanaf A: doel bereikt in stappen van hoogstens 25", m.values[14] == 1 and m.values[15] == 0
          and all(abs(m.writes[k][1] - ([BACKUP[m.writes[k][0]]] + [w[1] for w in m.writes[:k] if w[0] == m.writes[k][0]])[-1]) <= 25 for k in range(len(m.writes))))
    t.lm_stage("C")
    n = len(m.writes)
    t.lm_stage("B")
    check("10 terug naar trap B (lager) en dezelfde trap herhalen schrijft niets dubbel", m.values[14] == -9 and m.values[15] == -25 and len(m.writes) > n)
    t.lm_stage("D")
    check("11 trap D blijft binnen 100 van de back-up", m.values[15] == 5 and m.values[14] == 3)
    t.restore()
    check("12 restore zet alles terug", m.values == BACKUP)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


def _probe():
    """Schakelaar LM en kanteling van het lichaam (alleen lezen)."""
    import foot_contact_legs as f
    rd, close = f.make_reader([LM_PIN])
    pressed = rd([LM_PIN])[LM_PIN] == 0
    close()
    att = mutod_op({"op": "read_attitude"})
    return {"LM_schakelaar": "ingedrukt" if pressed else "los", "roll": att.get("roll_deg"), "pitch": att.get("pitch_deg")}


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", nargs="?", choices=["status", "probe-semantics", "probe-effect", "restore", "lm-stage"])
    ap.add_argument("stage", nargs="?", choices=list(LM_STAGES))
    ap.add_argument("--go", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if not args.cmd:
        ap.error("geef een opdracht")
    t = Tool()
    try:
        if args.cmd == "status":
            d = t.differences()
            print("kalibratie gelijk aan de back-up" if not d else f"verschillen met de back-up: " +
                  ", ".join(f"servo {s}: {v} (back-up {t.backup[s]})" for s, v in d.items()))
            print("LM-hoeken:", t.angles())
        elif args.cmd == "lm-stage":
            if args.stage is None:
                ap.error("geef een trap: A, B, C of D")
            tgt = {s_: t.backup[s_] + d_ for s_, d_ in LM_STAGES[args.stage].items()}
            if not args.go:
                print(f"DRY-RUN trap {args.stage}: femur {t.backup[14]} -> {tgt[14]}, tibia {t.backup[15]} -> {tgt[15]}; huidige verschillen: {t.differences() or 'geen'}")
                return 0
            t.lm_stage(args.stage, probe=_probe)
        elif not args.go:
            print(f"DRY-RUN ({args.cmd}): er wordt niets geschreven.")
            print({"probe-semantics": f"servo {PROBE_SERVO}: 0 -> {PROBE_VALUE} -> {PROBE_VALUE} -> terug 0",
                   "probe-effect": f"servo {EFFECT_SERVO}: {t.backup[EFFECT_SERVO]} -> {t.backup[EFFECT_SERVO] + EFFECT_DELTA} -> terug",
                   "restore": "alle afwijkende toegestane servo's terug naar de back-up"}[args.cmd])
            print("huidige verschillen met de back-up:", t.differences() or "geen")
        else:
            {"probe-semantics": t.probe_semantics, "probe-effect": t.probe_effect, "restore": t.restore}[args.cmd]()
    except Abort as exc:
        print(f"GESTOPT: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
