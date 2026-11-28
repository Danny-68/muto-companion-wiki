#!/usr/bin/env python3
"""contactd.py -- leest de voetcontact-schakelaars op de HOST en geeft de stabiele standen door aan de gait in de container.

De container heeft geen GPIO-bibliotheek (gpiod/lgpio), dus de pinnen worden hier gelezen: LF=13, LM=26, LR=19, RF=16, RM=21, RR=20
(active-low met pull-up: pin 0 = ingedrukt = contact). Een stand telt pas als hij STABLE_N metingen achter elkaar gelijk is
(4 ms x 2). TCP op 127.0.0.1:8421, regelprotocol:

    get   ->  {"t": 1795..., "age_ms": 3, "LF": 0|1, ... "RR": 0|1}      (1 = contact; age_ms = ouderdom van de laatste meting)

Optioneel `--log events.csv`: elke ruwe wissel als t_unix,pin,waarde (de eerste rijen zijn de beginstand). Stopt netjes op SIGTERM.
Alleen dit proces mag de pinnen claimen: foot_contact_*.py en walk_with_contacts.py (zonder --compensate) kunnen er niet naast draaien.

    python3 contactd.py --selftest        # offline, nagebootste pinnen
    python3 contactd.py --log /tmp/e.csv  # draaien
"""
import argparse
import json
import socket
import socketserver
import sys
import threading
import time

# 28 nov 2026: alle zes live bevestigd (foot_contact_legs.py). Fysieke pinnen: LF 33, LM 37, LR 35, RF 36, RM 40, RR 38; GND 39.
LEG_PINS = {"LF": 13, "LM": 26, "LR": 19, "RF": 16, "RM": 21, "RR": 20}
PORT = 8421
SAMPLE_S = 0.004
STABLE_N = 2


class Debounced:
    """Houdt per pin de stabiele stand bij (STABLE_N gelijke ruwe metingen achter elkaar)."""

    def __init__(self, pins, n=STABLE_N):
        self.n = n
        self.stable = {p: 1 for p in pins}
        self._cand = {p: (1, 0) for p in pins}

    def update(self, raw):
        for p, v in raw.items():
            cand, cnt = self._cand[p]
            cnt = cnt + 1 if v == cand else 1
            self._cand[p] = (v, cnt)
            if cnt >= self.n:
                self.stable[p] = v
        return dict(self.stable)


class Reader(threading.Thread):
    def __init__(self, read_all, pins, log_path=None, period=SAMPLE_S, clock=time.time, sleep=time.sleep):
        super().__init__(daemon=True)
        self.read_all, self.pins, self.period, self.clock, self.sleep = read_all, pins, period, clock, sleep
        self.deb = Debounced(pins)
        self.t_last = 0.0
        self.error = None
        self.lock = threading.Lock()
        self._halt = threading.Event()
        self._log = open(log_path, "w") if log_path else None
        if self._log:
            self._log.write("t_unix,pin,waarde\n")

    def run(self):
        try:
            last = self.read_all(self.pins)
            t = self.clock()
            for p in self.pins:
                self.deb.stable[p] = last[p]
                self.deb._cand[p] = (last[p], STABLE_N)
                self._write(t, p, last[p])
            self.t_last = t
            while not self._halt.is_set():
                self.sleep(self.period)
                cur = self.read_all(self.pins)
                t = self.clock()
                for p in self.pins:
                    if cur[p] != last[p]:
                        self._write(t, p, cur[p])
                last = cur
                with self.lock:
                    self.deb.update(cur)
                    self.t_last = t
        except Exception as exc:              # leesfout: melden via .error, de server meldt dan geen geldige standen meer
            self.error = exc
        finally:
            if self._log:
                self._log.close()

    def _write(self, t, p, v):
        if self._log:
            self._log.write(f"{t:.4f},{p},{v}\n")
            self._log.flush()

    def snapshot(self):
        with self.lock:
            st = dict(self.deb.stable)
            age = (self.clock() - self.t_last) * 1000.0 if self.t_last else None
        return st, age

    def stop(self):
        self._halt.set()
        self.join(timeout=2)


def make_server(reader, port=PORT):
    pin_leg = {p: l for l, p in LEG_PINS.items()}

    class H(socketserver.StreamRequestHandler):
        def handle(self):
            for line in self.rfile:
                if line.strip() != b"get":
                    continue
                st, age = reader.snapshot()
                if reader.error or age is None:
                    resp = {"t": time.time(), "error": str(reader.error or "nog geen meting")}
                else:
                    resp = {"t": time.time(), "age_ms": round(age, 1)}
                    resp.update({pin_leg[p]: (0 if v == 1 else 1) for p, v in st.items() if p in pin_leg})   # 1 = contact
                self.wfile.write((json.dumps(resp) + "\n").encode())

    class S(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True
    return S(("127.0.0.1", port), H)


def _selftest():
    import os
    import tempfile
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    d = Debounced([13])
    seq = [1, 1, 0, 1, 0, 0, 0, 1, 1]
    out = [d.update({13: v})[13] for v in seq]
    check("1 debounce: een enkele 0 telt niet, twee 0 achter elkaar wel, terug naar 1 na twee 1", out == [1, 1, 1, 1, 1, 0, 0, 0, 1])

    script = iter([{13: 1, 26: 1, 19: 1}, {13: 1, 26: 1, 19: 1}, {13: 0, 26: 1, 19: 1}, {13: 0, 26: 1, 19: 1}, {13: 0, 26: 0, 19: 1}])
    done = threading.Event()
    last = {13: 0, 26: 0, 19: 1}

    def reader_fn(pins):
        try:
            return next(script)
        except StopIteration:
            done.set()
            time.sleep(0.01)
            return last
    tmp = os.path.join(tempfile.mkdtemp(), "e.csv")
    r = Reader(reader_fn, [13, 26, 19], log_path=tmp, period=0.002)
    r.start()
    done.wait(2)
    time.sleep(0.05)
    srv = make_server(r, port=0)
    port = srv.server_address[1]
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    s = socket.create_connection(("127.0.0.1", port), timeout=2)
    f = s.makefile("rb")
    s.sendall(b"get\n")
    resp = json.loads(f.readline())
    check("2 server: LF (pin 13) en LM (pin 26) in contact, LR los; 1 = contact", resp.get("LF") == 1 and resp.get("LM") == 1 and resp.get("LR") == 0)
    check("3 age_ms aanwezig en klein", "age_ms" in resp and resp["age_ms"] < 500)
    s.sendall(b"onzin\nget\n")
    check("4 onbekende regel wordt genegeerd, volgende get werkt", "LF" in json.loads(f.readline()))
    r.stop()
    srv.shutdown()
    rows = [l.strip().split(",") for l in open(tmp).read().splitlines()[1:]]
    check("5 log: beginstand (3 rijen) + wissel 13 naar 0 + wissel 26 naar 0", [r_[1:] for r_ in rows] == [["13", "1"], ["26", "1"], ["19", "1"], ["13", "0"], ["26", "0"]])

    def broken(pins):
        raise OSError("gpio weg")
    r2 = Reader(broken, [13, 26, 19], period=0.002)
    r2.start(); r2.join(1)
    srv2 = make_server(r2, port=0)
    threading.Thread(target=srv2.serve_forever, daemon=True).start()
    s2 = socket.create_connection(("127.0.0.1", srv2.server_address[1]), timeout=2)
    s2.sendall(b"get\n")
    resp2 = json.loads(s2.makefile("rb").readline())
    check("6 leesfout: server geeft 'error' i.p.v. verzonnen standen", "error" in resp2 and "LF" not in resp2)
    srv2.shutdown()
    allp = list(LEG_PINS.values())
    state = {p: 1 for p in allp}
    state[LEG_PINS["RR"]] = 0
    state[LEG_PINS["LF"]] = 0
    r3 = Reader(lambda pins: {p: state[p] for p in pins}, allp, period=0.002)
    r3.start()
    time.sleep(0.05)
    srv3 = make_server(r3, port=0)
    threading.Thread(target=srv3.serve_forever, daemon=True).start()
    s3 = socket.create_connection(("127.0.0.1", srv3.server_address[1]), timeout=2)
    s3.sendall(b"get\n")
    resp3 = json.loads(s3.makefile("rb").readline())
    check("7 alle zes poten in het antwoord, alleen RR en LF in contact",
          {k: resp3.get(k) for k in LEG_PINS} == {"LF": 1, "LM": 0, "LR": 0, "RF": 0, "RM": 0, "RR": 1})
    r3.stop()
    srv3.shutdown()
    sys.path.insert(0, "/home/pi")
    import contact_analysis
    import foot_contact_legs
    check("8 een pin-toewijzing: contactd == contact_analysis == foot_contact_legs.KNOWN_PINS (6 unieke pinnen)",
          LEG_PINS == contact_analysis.LEG_PINS == foot_contact_legs.KNOWN_PINS and len(set(LEG_PINS.values())) == 6)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--log", default=None)
    ap.add_argument("--port", type=int, default=PORT)
    args = ap.parse_args(argv)
    if args.selftest:
        return _selftest()
    import signal
    sys.path.insert(0, "/home/pi")
    import foot_contact_legs as fcl
    pins = list(LEG_PINS.values())
    read_all, close = fcl.make_reader(pins)
    reader = Reader(read_all, pins, log_path=args.log)
    reader.start()
    srv = make_server(reader, port=args.port)
    signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=srv.shutdown, daemon=True).start())
    print(f"contactd luistert op 127.0.0.1:{args.port} (" + ", ".join(f"{k}={v}" for k, v in LEG_PINS.items()) + ")", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        reader.stop()
        close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
