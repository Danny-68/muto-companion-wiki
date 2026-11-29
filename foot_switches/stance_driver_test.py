#!/usr/bin/env python3
"""stance_driver_test.py -- houdt de ECHTE driver (PHOENIX_HOLD=1) de sta-stand vast, en stopt hij daarmee na een stopopdracht?

    python3 stance_driver_test.py          # dry-run: toont stand en schakelaars, stuurt niets
    python3 stance_driver_test.py --go     # BEWEEGT (klein, ter plekke, loopt niet); alleen na "start" van de gebruiker
Verloop: driver starten -> 8 s kijken (vasthouden) -> robot.stop -> 4 s kijken -> driver stoppen -> 2 s kijken.
"""
import json, os, socket, statistics as st, subprocess, sys, time

sys.path.insert(0, '/home/pi')
import contact_analysis as ca
import walk_with_contacts as wc

LEGS = ['RF', 'RM', 'RR', 'LR', 'LM', 'LF']
PINS = list(ca.LEG_PINS.values())
TARGET = {'RM': (-26, -12)}               # RM staat met opzet 4 mm lager; de rest (-30, -15)


def rpc(method):
    s = socket.create_connection(('127.0.0.1', 8420), timeout=5)
    s.sendall((json.dumps({'jsonrpc': '2.0', 'id': 1, 'method': method}) + '\n').encode())
    b = b''
    while not b.endswith(b'\n'):
        b += s.recv(65536)
    s.close()
    return json.loads(b)


def sample(read_all):
    r = rpc('robot.state')['result']
    sw = read_all(PINS)
    return {'t': time.time(), 'v': [r['servos'].get(str(i)) for i in range(1, 19)],
            'open': [n for n in LEGS if sw[ca.LEG_PINS[n]]], 'stop_uit': not r['safety']['deadman_active']}


def watch(read_all, seconds):
    rows, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        rows.append(sample(read_all))
        time.sleep(0.15)
    return rows


def show(name, rows):
    print(f'\n{name} ({len(rows)} metingen; waarden = mediaan van de laatste helft)')
    tail = rows[len(rows) // 2:]
    for i, leg in enumerate(LEGS):
        f = st.median(r['v'][3 * i + 1] for r in tail)
        t = st.median(r['v'][3 * i + 2] for r in tail)
        tf, tt = TARGET.get(leg, (-30, -15))
        off = 100 * sum(leg in r['open'] for r in tail) / len(tail)
        print(f"  {leg}: dij {f:+.0f} scheen {t:+.0f}  (opdracht {tf},{tt}; verschil {f - tf:+.0f},{t - tt:+.0f})  schakelaar open {off:.0f}%")


def main(argv):
    go = '--go' in argv
    out = os.path.join('/home/pi/walk_runs', time.strftime('%Y%m%d_%H%M%S') + '_standdriver') if go else '/tmp'
    os.makedirs(out, exist_ok=True)
    _, read_all, close = wc.start_contactd(os.path.join(out, 'events.csv'))
    try:
        show('NU', watch(read_all, 1.0))
        if not go:
            print('\nDRY-RUN: niets gestuurd. Met --go (na akkoord) start de driver en houdt hij de sta-stand vast.')
            return 0
        if subprocess.run(['docker', 'exec', 'humble_run', 'pgrep', '-f', '[p]hoenix_driver.py'], capture_output=True).returncode == 0:
            print('FOUT: er draait al een phoenix_driver')
            return 2
        data = {}
        try:
            if not wc.start_phoenix_driver(60.0, hold=True):
                return 4
            data['vasthouden'] = watch(read_all, 8.0)
            before = rpc('robot.state')['result']['safety']['stop_epoch']
            rpc('robot.stop')
            print(f'robot.stop gestuurd (stop_epoch was {before})')
            data['na stop'] = watch(read_all, 4.0)
        finally:
            wc.stop_phoenix_driver()
        data['driver uit'] = watch(read_all, 2.0)
        for name, rows in data.items():
            show(name.upper(), rows)
        log = subprocess.run(['docker', 'exec', 'humble_run', 'cat', '/tmp/phoenix_driver.log'], capture_output=True, text=True).stdout
        for line in log.splitlines():
            if 'vasthouden' in line or 'ERROR' in line:
                print('driver:', line.split(']: ', 1)[-1])
        with open(os.path.join(out, 'metingen.json'), 'w') as fh:
            json.dump(data, fh)
        print('opgeslagen in', out)
        return 0
    finally:
        close()


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
