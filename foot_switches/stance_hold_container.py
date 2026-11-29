#!/usr/bin/env python3
"""stance_hold_container.py -- (in de container) stuurt de sta-stand van de looppas en leest steeds de servohoeken. BEWEEGT de robot
een klein stukje; alleen starten via stance_hold_test.py --go. Met --fake wordt er niets naar mutod gestuurd (offline controle).

  A  een keer sturen (zoals de driver bij het starten), 1,5 s kijken (de veiligheidsstop van mutod valt na 0,6 s)
  B  5 s lang 20x per seconde sturen (vasthouden), meekijken
  C  loslaten, 3 s kijken
Stopt direct (en stuurt niets meer) als roll of pitch meer dan TILT_LIMIT graden van het begin afwijkt.
Uitvoer: een JSON-regel per meting op stdout.
"""
import io, contextlib, json, sys, time

sys.path.insert(0, '/root')
TILT_LIMIT = 8.0
HOLD_S, HOLD_HZ = 5.0, 20.0


def main(fake):
    with contextlib.redirect_stdout(io.StringIO()):
        from phoenix_gait import NEUTRAL_POS, apply_neutral_adjust, set_exec_time
        from phoenix_driver import NEUTRAL_ADJUST_MM
        from mutod_client import MutodClient, MutodSerialShim
        from MutoLib import Servo, Leg, point3d

    class Fake:
        sent = 0
        def send_command(self, c):
            if c.get('op') == 'raw_frames':
                Fake.sent += 1
                return {'ok': True}
            return {'result': {'servos': {str(i): 0 for i in range(1, 19)}, 'safety': {'deadman_active': True}}}
        def read_attitude(self):
            return {'roll_deg': 0.0, 'pitch_deg': 0.0}

    cli = Fake() if fake else MutodClient()
    shim = MutodSerialShim(cli)
    apply_neutral_adjust(NEUTRAL_ADJUST_MM)
    servo = Servo(shim)
    legs = [Leg(i, servo) for i in range(6)]

    def send():
        with contextlib.redirect_stdout(io.StringIO()):
            for i, leg in enumerate(legs):
                leg.move_tip(point3d(*NEUTRAL_POS[i]))
        shim.flush_batch()

    base = cli.read_attitude()

    def sample(phase, t0):
        r = cli.send_command({'jsonrpc': '2.0', 'id': 1, 'method': 'robot.state'})['result']
        a = cli.read_attitude()
        print(json.dumps({'t': time.time(), 'fase': phase, 'dt': round(time.monotonic() - t0, 3),
                          'servos': [r['servos'].get(str(i)) for i in range(1, 19)], 'deadman': r['safety']['deadman_active'],
                          'roll': a['roll_deg'], 'pitch': a['pitch_deg']}), flush=True)
        if abs(a['roll_deg'] - base['roll_deg']) > TILT_LIMIT or abs(a['pitch_deg'] - base['pitch_deg']) > TILT_LIMIT:
            print(json.dumps({'afgebroken': 'kanteling te groot'}), flush=True)
            sys.exit(3)

    def watch(phase, t0, seconds, every=0.1):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            sample(phase, t0)
            time.sleep(every)

    sample('voor', time.monotonic())
    t0 = time.monotonic()                       # A: een keer sturen
    set_exec_time(shim, 18)
    shim.flush_batch()
    send()
    watch('A', t0, 1.5)
    t0 = time.monotonic()                       # B: vasthouden
    n = 0
    while time.monotonic() - t0 < HOLD_S:
        send()
        n += 1
        if n % int(HOLD_HZ / 4) == 0:
            sample('B', t0)
        time.sleep(1.0 / HOLD_HZ)
    t0 = time.monotonic()                       # C: loslaten
    watch('C', t0, 3.0)
    set_exec_time(shim, 0)                      # zoals de driver bij het afsluiten
    shim.flush_batch()
    t0 = time.monotonic()
    watch('D', t0, 1.5)


if __name__ == '__main__':
    main('--fake' in sys.argv)
