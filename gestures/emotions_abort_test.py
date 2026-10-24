#!/usr/bin/env python3
"""emotions_abort_test.py -- 6 okt 2026. Bewijst dat een robot.stop een LOPEND gebaar afbreekt, en meet hoe snel.

Speelt een gebaar af en stuurt na STOP_AFTER_S seconden zelf een robot.stop (via een aparte verbinding, precies zoals de
stem-listener of een noodstop dat doet). Meet:
  - hoelang het duurt van robot.stop tot de speler stopt met frames sturen,
  - hoeveel frames er na de stop nog zijn verstuurd (verwacht: hooguit 1),
  - dat de speler zelf GEEN tweede stop stuurt (stop kwam al van buiten),
  - de eindstand van de benen ~1.5 s later (stay_put van mutod zet ze neer).
Standaard een DROGE run met nep-onderdelen (logica testen); --live raakt de echte robot.

  python3 emotions_abort_test.py                      # droog
  python3 emotions_abort_test.py --live [gebaar] [schaal]
"""
import sys
import threading
import time

sys.path.insert(0, "/home/pi")
import emotions as em  # noqa: E402

LIVE = "--live" in sys.argv
args = [a for a in sys.argv[1:] if not a.startswith("--")]
GESTURE = args[0] if args else "curious"
SCALE = float(args[1]) if len(args) > 1 else 0.5
STOP_AFTER_S = 2.0

t_stop = {}
extra_stops = []

if LIVE:
    import mutod_client

    shim, get_state, own_stop = em._connect_live()
    stop_client = mutod_client.MutodClient()      # aparte verbinding, zoals een externe stopper

    def external_stop():
        stop_client.send_command({"jsonrpc": "2.0", "id": 1, "method": "robot.stop", "params": {}})

    def read_angles():
        return get_state().get("servos", {})
else:
    class _Shim:
        frames = 0

        def write(self, d):
            return len(d)

        def flush_batch(self):
            _Shim.frames += 1

        def read(self, n=1):
            return b""

        def reset_input_buffer(self):
            pass

        is_open = True

    epoch = {"n": 0}

    def get_state():
        return {"safety": {"stop_epoch": epoch["n"]}, "move": {"requested": [0.0, 0.0, 0.0]}, "servos": {}}

    def external_stop():
        epoch["n"] += 1

    def own_stop():
        extra_stops.append(1)

    shim = _Shim()

    def read_angles():
        return {}


def _stopper():
    time.sleep(STOP_AFTER_S + em.HOLD_FIRST_S)
    t_stop["issued"] = time.monotonic()
    external_stop()
    t_stop["done"] = time.monotonic()


def _own_stop():
    extra_stops.append(1)
    own_stop()


print(f"{'LIVE' if LIVE else 'DROOG'}: gebaar {GESTURE!r} op schaal {SCALE}, robot.stop na {STOP_AFTER_S + em.HOLD_FIRST_S:.1f} s")
player = em.GesturePlayer(shim, get_state, _own_stop)
threading.Thread(target=_stopper, daemon=True).start()
res = player.play(GESTURE, SCALE)
t_end = time.monotonic()
print("speler-resultaat:", res)

ok = True
issued = t_stop.get("issued")
if issued is None:
    print("FOUT: de stop is nooit verstuurd (gebaar was al klaar?)")
    ok = False
else:
    latency = t_end - issued
    expected_frame = int((STOP_AFTER_S + em.HOLD_FIRST_S) * em.PLAY_RATE_HZ) - int(em.HOLD_FIRST_S * em.PLAY_RATE_HZ)
    print(f"van robot.stop tot de speler stopt: {latency * 1000:.0f} ms (inclusief de stop-aanroep zelf: {(t_stop['done'] - issued) * 1000:.0f} ms)")
    print(f"frames verstuurd: {res['frames_sent']} van {res['frames_total']} (stop kwam rond frame {expected_frame})")
    if res["status"] != "aborted" or "stop" not in res["reason"]:
        print("FOUT: gebaar is niet afgebroken door de stop")
        ok = False
    if res["frames_sent"] > expected_frame + 3:
        print("FOUT: er zijn te veel frames na de stop verstuurd")
        ok = False
    if latency > 0.5:
        print("FOUT: afbreken duurde langer dan 0.5 s")
        ok = False
    if extra_stops:
        print("FOUT: de speler stuurde zelf nog een tweede stop (verwacht: geen, de stop kwam al van buiten)")
        ok = False

if LIVE:
    time.sleep(1.5)
    ang = read_angles()
    print("hoeken 1.5 s na de stop (servo-id: graden; servo 8 leest altijd 0 = bekende vaste uitlezing):",
          {k: ang[k] for k in sorted(ang, key=int)} if ang else "n.v.t.")
    st = get_state()
    print("mutod na de stop: move", st["move"]["requested"], "| safety", st["safety"])

print("\nRESULTAAT:", "AFBREKEN WERKT" if ok else "MISLUKT")
sys.exit(0 if ok else 1)
