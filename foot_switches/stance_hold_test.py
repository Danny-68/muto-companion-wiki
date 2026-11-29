#!/usr/bin/env python3
"""stance_hold_test.py -- waarom staan RF, RR en LM in rust anders dan de andere poten?

    python3 stance_hold_test.py            # dry-run: toont stand en schakelaars, stuurt niets
    python3 stance_hold_test.py --fake     # offline controle van het hele script (stuurt niets)
    python3 stance_hold_test.py --go       # BEWEEGT (klein, ter plekke); alleen na "start" van de gebruiker
Uitvoer ook in walk_runs/<tijd>_stand/metingen.jsonl
"""
import json, os, socket, subprocess, sys, threading, time

sys.path.insert(0, '/home/pi')
import contact_analysis as ca
from walk_with_contacts import start_contactd

LEGS = ['RF', 'RM', 'RR', 'LR', 'LM', 'LF']
PINS = list(ca.LEG_PINS.values())


def state():
    s = socket.create_connection(('127.0.0.1', 8420), timeout=5)
    s.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.state"}\n')
    b = b''
    while not b.endswith(b'\n'):
        b += s.recv(65536)
    s.close()
    sv = json.loads(b)['result']['servos']
    return [sv.get(str(i)) for i in range(1, 19)]


def angles(v):
    return '  '.join(f"{n} {v[3 * i + 1]:>3},{v[3 * i + 2]:>3}" for i, n in enumerate(LEGS))


def main(argv):
    go, fake = '--go' in argv, '--fake' in argv
    out = os.path.join('/home/pi/walk_runs', time.strftime('%Y%m%d_%H%M%S') + '_stand') if go else '/tmp'
    os.makedirs(out, exist_ok=True)
    _, read_all, close = start_contactd(os.path.join(out, 'events.csv'))
    try:
        now = read_all(PINS)
        sw = lambda r: ' '.join(f"{n}={'dicht' if r[ca.LEG_PINS[n]] == 0 else 'OPEN '}" for n in LEGS)
        print('nu  hoeken (dij,scheen):', angles(state()))
        print('nu  schakelaars       :', sw(now))
        if not (go or fake):
            print('DRY-RUN: niets gestuurd. Met --go (na akkoord) gaat de robot in de sta-stand van de looppas.')
            return 0
        for f in ('phoenix_driver.py', 'phoenix_gait.py', 'mutod_client.py', 'contact_compensator.py', 'stance_hold_container.py'):
            subprocess.run(['docker', 'cp', f'/home/pi/{f}', f'humble_run:/root/{f}'], check=True, capture_output=True)
        cmd = ('source /opt/ros/humble/setup.bash && source /root/yahboomcar_ros2_ws/software/library_ws_humble/install/setup.bash && '
               'source /root/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash && cd /root && python3 stance_hold_container.py'
               + (' --fake' if fake else ''))
        switches, halt = [], threading.Event()

        def poll():
            while not halt.is_set():
                switches.append((time.time(), read_all(PINS)))
                time.sleep(0.05)
        th = threading.Thread(target=poll, daemon=True)
        th.start()
        p = subprocess.run(['docker', 'exec', 'humble_run', 'bash', '-c', cmd], capture_output=True, text=True, timeout=60)
        halt.set()
        th.join(2)
        rows = [json.loads(l) for l in p.stdout.splitlines() if l.startswith('{')]
        if p.returncode != 0 or not rows:
            print('FOUT/afgebroken (code %d):' % p.returncode, (p.stdout + p.stderr)[-800:])
            return 1
        with open(os.path.join(out, 'metingen.jsonl'), 'w') as fh:
            for r in rows:
                r['schakelaars'] = min(switches, key=lambda s: abs(s[0] - r['t']))[1]
                fh.write(json.dumps(r) + '\n')
        last = None
        for r in rows:
            key = (r['fase'], tuple(r['servos']), tuple(sorted(r['schakelaars'].items())), r['deadman'])
            if key != last:
                print(f"{r['fase']:4s} {r['dt']:5.2f}s stop={'aan' if r['deadman'] else 'uit'} | {angles(r['servos'])} | "
                      f"open: {','.join(n for n in LEGS if r['schakelaars'][ca.LEG_PINS[n]]) or '-'} | r {r['roll']:+.1f} p {r['pitch']:+.1f}")
            last = key
        print(f'{len(rows)} metingen' + (f', opgeslagen in {out}' if go else ' (nep, niets gestuurd)'))
        return 0
    finally:
        close()


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
