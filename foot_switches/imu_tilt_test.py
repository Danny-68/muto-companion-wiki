#!/usr/bin/env python3
"""imu_tilt_test.py -- welke kant is positief en hoe snel reageert de IMU? Jij kantelt de robot met de hand; er gaat GEEN opdracht
naar de motoren (alleen piepjes, IMU en schakelaars lezen).

    python3 imu_tilt_test.py            # dry-run: leest 2 s mee, geen piepjes
    python3 imu_tilt_test.py --go       # 40 s met piepjes
    python3 imu_tilt_test.py --selftest

Piepsignalen:  1 kort  = voorkant ~3 cm optillen en vasthouden      1 lang = neerzetten
               2 kort  = linkerkant ~3 cm optillen en vasthouden    1 lang = neerzetten
               3 kort  = voorkant snel optillen en meteen neerzetten
               2 lang  = klaar
"""
import csv, json, os, socket, statistics as st, sys, threading, time

sys.path.insert(0, '/home/pi')
import contact_analysis as ca

LEGS = ['RF', 'RM', 'RR', 'LR', 'LM', 'LF']
CUES = [(6.0, 1, 'kort'), (12.0, 1, 'lang'), (18.0, 2, 'kort'), (24.0, 1, 'lang'), (30.0, 3, 'kort'), (38.0, 2, 'lang')]
DURATION, RATE_HZ, THRESH_DEG, CLEAR_DEG = 40.0, 25.0, 0.7, 1.0
PHASES = {'voorkant': (6.0, 17.0, ('LF', 'RF'), 'pitch'), 'linkerkant': (18.0, 29.0, ('LF', 'LM', 'LR'), 'roll'),
          'voorkant snel': (30.0, 37.5, ('LF', 'RF'), 'pitch')}


def analyse(samples, opens):
    """samples = [(t, roll, pitch)] in s sinds de start; opens = {poot: [tijden waarop de schakelaar losliet]}; closed-at-start
    poten staan in opens (ook met een lege lijst). -> dict per fase."""
    base = [s for s in samples if 1.0 <= s[0] <= 5.5]
    r0, p0 = st.mean(s[1] for s in base), st.mean(s[2] for s in base)
    out = {'basis': (r0, p0), 'ruis': (st.pstdev(s[1] for s in base), st.pstdev(s[2] for s in base))}
    for name, (a, b, legs, axis) in PHASES.items():
        win = [(t, r - r0, p - p0) for t, r, p in samples if a <= t <= b]
        if not win:
            continue
        peak_r = max(win, key=lambda s: abs(s[1]))[1]
        peak_p = max(win, key=lambda s: abs(s[2]))[2]
        main = peak_p if axis == 'pitch' else peak_r
        sign = None if abs(main) < CLEAR_DEG else (1 if main > 0 else -1)
        t_imu = next((t for t, r, p in win if abs(p if axis == 'pitch' else r) > THRESH_DEG), None)
        sw = [t for leg in legs for t in opens.get(leg, []) if a <= t <= b]
        t_sw = min(sw) if sw else None
        out[name] = {'as': axis, 'piek_roll': peak_r, 'piek_pitch': peak_p, 'teken': sign,
                     'vertraging': None if t_imu is None or t_sw is None else t_imu - t_sw}
    tail = [s for s in samples if s[0] >= 37.0]
    out['terug'] = (st.mean(s[1] for s in tail) - r0, st.mean(s[2] for s in tail) - p0) if tail else None
    return out


def report(res, rate):
    print(f"gemeten {rate:.1f} keer per seconde; rust: roll {res['basis'][0]:+.2f} pitch {res['basis'][1]:+.2f} gr "
          f"(ruis {res['ruis'][0]:.2f} / {res['ruis'][1]:.2f})")
    for name in PHASES:
        r = res.get(name)
        if not r:
            continue
        s = {1: 'POSITIEF', -1: 'NEGATIEF', None: 'niet duidelijk (te weinig gekanteld)'}[r['teken']]
        d = '-' if r['vertraging'] is None else f"{r['vertraging']:+.2f} s"
        print(f"{name:14s}: piek roll {r['piek_roll']:+.1f}, pitch {r['piek_pitch']:+.1f} gr -> {r['as']} is {s}; "
              f"van eerste schakelaar los tot {THRESH_DEG} gr: {d}")
    if res['terug']:
        print(f"na afloop t.o.v. rust: roll {res['terug'][0]:+.2f}, pitch {res['terug'][1]:+.2f} gr")


def op(msg, timeout=5):
    s = socket.create_connection(('127.0.0.1', 8420), timeout=timeout)
    s.sendall((json.dumps(msg) + '\n').encode())
    b = b''
    while not b.endswith(b'\n'):
        b += s.recv(65536)
    s.close()
    return json.loads(b)


def preflight(call):
    """-> None als mutod de IMU kan uitlezen (5x achter elkaar), anders de foutmelding. Zonder dit draait de test voor niets."""
    for _ in range(5):
        try:
            r = call({'op': 'read_attitude'})
        except OSError as exc:
            return f'mutod niet bereikbaar: {exc}'
        if not r.get('ok'):
            return str(r.get('error'))
    return None


def beeper(t0, halt):
    for at, n, kind in CUES:
        if halt.wait(max(0.0, t0 + at - time.monotonic())):
            return
        length = 1 if kind == 'kort' else 8
        for _ in range(n):
            r = op({'op': 'buzzer', 'timeout': length})
            if not r.get('ok'):
                print('WAARSCHUWING: piep mislukt:', r.get('error'), flush=True)
            time.sleep(length * 0.1 + 0.25)


def main(argv):
    from walk_with_contacts import start_contactd
    go = '--go' in argv
    problem = preflight(op)
    if problem:
        print(f'NIET GESTART: de IMU is niet uit te lezen ({problem}). Er is niet gepiept.')
        return 2
    out = os.path.join('/home/pi/walk_runs', time.strftime('%Y%m%d_%H%M%S') + '_imu') if go else '/tmp'
    os.makedirs(out, exist_ok=True)
    events = os.path.join(out, 'events.csv')
    _, read_all, close = start_contactd(events)
    pins = list(ca.LEG_PINS.values())
    samples, halt = [], threading.Event()
    try:
        sw = read_all(pins)
        closed = [n for n in LEGS if sw[ca.LEG_PINS[n]] == 0]
        print('schakelaars dicht bij de start:', ', '.join(closed) or 'geen')
        wall0, t0 = time.time(), time.monotonic()
        if go:
            threading.Thread(target=beeper, args=(t0, halt), daemon=True).start()
        end = DURATION if go else 2.0
        while time.monotonic() - t0 < end:
            a = time.monotonic()
            r = op({'op': 'read_attitude'})
            if r.get('ok'):
                samples.append((a - t0, r['roll_deg'], r['pitch_deg']))
            time.sleep(max(0.0, 1.0 / RATE_HZ - (time.monotonic() - a)))
    finally:
        halt.set()
        close()
    if not go:
        print(f"DRY-RUN: {len(samples)} metingen, roll {samples[-1][1]:+.2f} pitch {samples[-1][2]:+.2f} gr. Geen piepjes.")
        return 0
    opens = {n: [] for n in closed}
    with open(events) as fh:
        for row in csv.DictReader(fh):
            leg = next(n for n in LEGS if ca.LEG_PINS[n] == int(row['pin']))
            t = float(row['t_unix']) - wall0
            if leg in opens and int(row['waarde']) == 1 and t > 0:
                opens[leg].append(t)
    with open(os.path.join(out, 'imu.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['t_s', 'roll_deg', 'pitch_deg'])
        w.writerows([[f'{t:.3f}', r, p] for t, r, p in samples])
    if sum(1 for s in samples if 1.0 <= s[0] <= 5.5) < 10 or len(samples) < 0.8 * DURATION * RATE_HZ:
        print(f'TEST ONGELDIG: te weinig metingen ({len(samples)}); is de verbinding weggevallen?')
        return 2
    report(analyse(samples, opens), len(samples) / DURATION)
    print('opgeslagen in', out)
    return 0


def _selftest():
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1

    def synth(front=3.0, left=-2.5, lag=0.15):
        s = []
        for k in range(int(DURATION * RATE_HZ)):
            t = k / RATE_HZ
            ramp = lambda a, b: max(0.0, min(1.0, (t - a) / 1.0, (b - t) / 1.0))      # 1 s op, 1 s af
            p = 0.4 + front * ramp(7.0 + lag, 13.0 + lag) + front * ramp(30.5 + lag, 33.0 + lag)
            r = -1.2 + left * ramp(19.0 + lag, 25.0 + lag)
            s.append((t, r, p))
        return s
    opens = {'LF': [7.0, 19.0, 30.5], 'RF': [7.05, 30.55], 'LM': [19.02], 'LR': []}
    res = analyse(synth(), opens)
    check('1 rustwaarde gevonden', abs(res['basis'][0] + 1.2) < 1e-9 and abs(res['basis'][1] - 0.4) < 1e-9)
    check('2 voorkant omhoog = pitch positief', res['voorkant']['teken'] == 1 and abs(res['voorkant']['piek_pitch'] - 3.0) < 0.2)
    check('3 linkerkant omhoog = roll negatief', res['linkerkant']['teken'] == -1)
    d = res['voorkant']['vertraging']
    check(f'4 vertraging = ophalen tot 0,7 gr + IMU-vertraging ({d:.2f} s, verwacht ~0,39)', 0.33 <= d <= 0.45)
    check('5 omgekeerd teken wordt herkend', analyse(synth(front=-3.0), opens)['voorkant']['teken'] == -1)
    check('6 te weinig gekanteld: niet duidelijk', analyse(synth(front=0.5), opens)['voorkant']['teken'] is None)
    check('7 zonder schakelaarwissel geen vertraging, wel een teken',
          analyse(synth(), {})['voorkant']['vertraging'] is None and analyse(synth(), {})['voorkant']['teken'] == 1)
    check('8 na afloop terug op rust', all(abs(v) < 0.05 for v in res['terug']))
    check('9 piepschema: elke optilfase heeft een startsein en eindigt voor de volgende',
          [c[0] for c in CUES] == sorted(c[0] for c in CUES) and all(any(abs(c[0] - a) < 1e-9 for c in CUES) for a, *_ in PHASES.values()))
    check('10 voorcontrole: goed als mutod leest', preflight(lambda m: {'ok': True}) is None)
    check('11 voorcontrole: weigert bij leesfout', preflight(lambda m: {'ok': False, 'error': 'I/O'}) == 'I/O')
    def down(m):
        raise ConnectionRefusedError('dicht')
    check('12 voorcontrole: weigert als mutod weg is', 'niet bereikbaar' in preflight(down))
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(_selftest() if '--selftest' in sys.argv else main(sys.argv[1:]))
