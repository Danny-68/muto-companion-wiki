#!/usr/bin/env python3
"""Offline zelftest voor emotions.GesturePlayer (6 okt 2026). Raakt GEEN hardware en geen mutod: een nep-klok,
een nep-mutod-client achter de ECHTE MutodSerialShim, en een nep robot.state. Test vooral de afbreeklogica
(stop_epoch, andere beweging, mutod-fout, timing) en de weigeringen vooraf."""
import sys

sys.path.insert(0, "/home/pi")

import emotions as em  # noqa: E402
import mutod_client  # noqa: E402

failures = 0


def check(name, cond):
    global failures
    print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
    if not cond:
        failures += 1


class Clock:
    def __init__(self):
        self.t = 0.0
        self.sleeps = []

    def monotonic(self):
        return self.t

    def sleep(self, s):
        self.sleeps.append(s)
        self.t += s


class FakeClient:
    """Staat achter MutodSerialShim: telt batches/frames, kan op commando falen of de klok laten lopen."""

    def __init__(self, clock=None):
        self.batches = 0
        self.frames = 0
        self.fail_at_batch = None
        self.advance_per_batch = 0.0
        self.clock = clock

    def send_command(self, cmd):
        assert cmd.get("op") == "raw_frames", f"onverwachte opdracht {cmd}"
        self.batches += 1
        if self.fail_at_batch is not None and self.batches >= self.fail_at_batch:
            return {"ok": False, "error": "nep-fout"}
        self.frames += len(cmd["frames_hex"])
        if self.clock and self.advance_per_batch:
            self.clock.t += self.advance_per_batch
        return {"ok": True}


class FakeState:
    def __init__(self):
        self.epoch = 0
        self.move = [0.0, 0.0, 0.0]
        self.calls = 0
        self.change_epoch_at_call = None
        self.move_at_call = None
        self.raise_at_call = None
        self.omit_epoch = False

    def __call__(self):
        self.calls += 1
        if self.raise_at_call is not None and self.calls >= self.raise_at_call:
            raise ConnectionError("nep: verbinding weg")
        if self.change_epoch_at_call is not None and self.calls >= self.change_epoch_at_call:
            self.epoch += 1
            self.change_epoch_at_call = None
        if self.move_at_call is not None and self.calls >= self.move_at_call:
            self.move = [0.03, 0.0, 0.0]
        safety = {"deadman_active": True}
        if not self.omit_epoch:
            safety["stop_epoch"] = self.epoch
        return {"safety": safety, "move": {"requested": list(self.move)}}


def build(**kw):
    clock = Clock()
    client = FakeClient(clock)
    state = FakeState()
    stops = []
    player = em.GesturePlayer(mutod_client.MutodSerialShim(client), state, lambda: stops.append(1), clock=clock.monotonic, sleep=clock.sleep)
    return player, client, state, stops, clock


# 1. volledig gebaar
p, c, st, stops, clk = build()
res = p.play("curious", 0.5)
frames, _ = em.gesture_frames(em.GESTURES["curious"], 0.5)  # op PLAY_RATE_HZ
check("1a gebaar voltooid", res["status"] == "completed")
check("1b alle frames verstuurd (1 batch per frame)", res["frames_sent"] == len(frames) and c.batches == len(frames))
check("1c 18 motor-frames per pose (3 per poot x 6 poten)", c.frames == 18 * len(frames))
check("1d laatste pose = exact de stand", p.last_pose == (0, 0, em.BASELINE_TZ_MM, 0, 0, 0))
check("1e stop_fn NIET aangeroepen bij succes", stops == [])
check("1f robot.state gepold (elk frame)", st.calls >= len(frames) // em.POLL_EVERY_FRAMES)
expected = em.HOLD_FIRST_S + len(frames) / em.PLAY_RATE_HZ + em.HOLD_LAST_S
check(f"1g totale tijd klopt ({sum(clk.sleeps):.2f}s ~ {expected:.2f}s)", abs(sum(clk.sleeps) - expected) < 0.05)

# 1h. gebaar MET vasthoudfase (sad): elk frame moet mutod bereiken (deadman-keepalive), anders breekt stay_put() het af
p, c, st, stops, clk = build()
res = p.play("sad", 0.5)
sad_frames, _ = em.gesture_frames(em.GESTURES["sad"], 0.5)
check("1h sad voltooid", res["status"] == "completed")
check("1i sad: elke pose bereikt mutod (1 batch per frame, ook tijdens het vasthouden)", c.batches == len(sad_frames))
check("1j sad: keepalive-hersturen zijn gebruikt tijdens de vasthoudfase", res["keepalive_resends"] > 0)
check("1k curious (continu) heeft geen keepalive nodig", build()[0].play("curious", 0.5)["keepalive_resends"] == 0)

# 2. stop_epoch verandert halverwege (stem-/noodstop)
p, c, st, stops, clk = build()
st.change_epoch_at_call = 20      # poll elk frame -> ~frame 19
res = p.play("curious", 0.5)
check("2a afgebroken door stop", res["status"] == "aborted" and "stop" in res["reason"])
check("2b stopt direct (<= 1 frame na de stop)", 18 <= res["frames_sent"] <= 20)
sent_at_abort = c.batches
check("2c stop_fn NIET nogmaals aangeroepen (stop kwam al van buiten)", stops == [])
check("2d daarna geen frames meer", c.batches == sent_at_abort)

# 3. andere beweging-opdracht
p, c, st, stops, clk = build()
st.move_at_call = 10
res = p.play("yes", 0.5)
check("3a afgebroken door andere beweging", res["status"] == "aborted" and "beweging" in res["reason"])
check("3b stop_fn WEL aangeroepen (benen neerzetten)", stops == [1])

# 4. robot.state valt weg midden in het gebaar
p, c, st, stops, clk = build()
st.raise_at_call = 15
res = p.play("no", 0.5)
check("4a afgebroken bij verbindingsfout state", res["status"] == "aborted" and "mutod-fout" in res["reason"])
check("4b stop_fn geprobeerd", stops == [1])

# 5. flush faalt
p, c, st, stops, clk = build()
c.fail_at_batch = 30
res = p.play("excited", 0.5)
check("5a afgebroken bij mutod raw_frames-fout", res["status"] == "aborted" and "mutod-fout" in res["reason"])
check("5b stop_fn geprobeerd", stops == [1])
check("5c niet meer frames verstuurd dan de fout toestond", res["frames_sent"] <= 30)

# 6. weigert als de robot al beweegt
p, c, st, stops, clk = build()
st.move = [0.0, 0.0, 0.09]
res = p.play("curious", 0.5)
check("6a geweigerd: robot beweegt", res["status"] == "refused" and c.batches == 0)

# 7. weigert zonder stop_epoch (oude mutod)
p, c, st, stops, clk = build()
st.omit_epoch = True
res = p.play("curious", 0.5)
check("7 geweigerd: mutod mist stop_epoch", res["status"] == "refused" and c.batches == 0 and "stop_epoch" in res["reason"])

# 8. weigert een niet-gevalideerde combinatie (te grote schaal)
p, c, st, stops, clk = build()
res = p.play("sad", 1.5)
check("8 geweigerd: sad op schaal 1.5 niet gevalideerd, niets verstuurd", res["status"] == "refused" and c.batches == 0 and "niet gevalideerd" in res["reason"])

# 9. onbekend gebaar
p, c, st, stops, clk = build()
res = p.play("dance", 0.5)
check("9 geweigerd: onbekend gebaar", res["status"] == "refused" and c.batches == 0)

# 10. timing loopt achter (traag mutod) -> afbreken
p, c, st, stops, clk = build()
c.advance_per_batch = 1.0         # elke batch kost 1 s: veel te traag voor 40 Hz
res = p.play("curious", 0.5)
check("10a afgebroken door achterlopende timing", res["status"] == "aborted" and "achter" in res["reason"])
check("10b stop_fn aangeroepen", stops == [1])
check("10c hooguit enkele frames verstuurd", res["frames_sent"] <= 3)

# 11. state is onleesbaar vooraf
p, c, st, stops, clk = build()
st.raise_at_call = 1
res = p.play("curious", 0.5)
check("11 geweigerd: robot.state onleesbaar vooraf", res["status"] == "refused" and c.batches == 0)

# ---- gewrichtshoek-gebaren (sad_tuck, hand-gepost) ----
import json, os, tempfile
from mutod import protocol as _proto

p, c, st, stops, clk = build()
res = p.play_joint("sad_tuck")
jframes = em.joint_frames(em.JOINT_GESTURES["sad_tuck"])
check("J1 sad_tuck voltooid", res["status"] == "completed")
check("J2 elk frame = 18 motor-frames (1 batch per frame)", c.batches == len(jframes) and c.frames == 18 * len(jframes))
check("J3 laatste frame = exact de stand", {s: round(a) for s, a in p.last_pose.items()} == em.stance_angles())
check("J4 geen keepalive nodig (elk frame heeft nieuwe 18 frames)", res["keepalive_resends"] == 0)

# frames decoderen: allemaal MOTOR (toegestaan via raw_frames) en met de juiste servo-id's
decoded = []
class _Cap:
    def __init__(self): self.frames = []
    def send_command(self, cmd):
        self.frames += [bytes.fromhex(h) for h in cmd["frames_hex"]]; return {"ok": True}
cap = _Cap(); clk2 = Clock()
pl = em.GesturePlayer(mutod_client.MutodSerialShim(cap), FakeState(), lambda: None, clock=clk2.monotonic, sleep=clk2.sleep)
pl.play_joint("sad_tuck")
parsed = [_proto.parse_write_frame(f) for f in cap.frames]
check("J5 alle frames zijn geldige write-frames", all(x is not None for x in parsed))
check("J6 alleen MOTOR (0x40), toegestaan via raw_frames", all(x[0] == _proto.MOTOR and x[0] in _proto.RAW_FRAME_ALLOWED_ADDRESSES for x in parsed))
check("J7 servo-id's 1..18 allemaal gebruikt", {x[1][0] for x in parsed} == set(range(1, 19)))

# afbreken door stop
p, c, st, stops, clk = build()
st.change_epoch_at_call = 30
res = p.play_joint("sad_tuck")
check("J8 afgebroken door stop, stop_fn niet nogmaals", res["status"] == "aborted" and "stop" in res["reason"] and stops == [])
check("J9 stopt direct (<= 1 frame na de stop)", 28 <= res["frames_sent"] <= 30)

# weigeringen
p, c, st, stops, clk = build(); st.move = [0.0, 0.0, 0.09]
check("J10 geweigerd: robot beweegt", p.play_joint("sad_tuck")["status"] == "refused" and c.batches == 0)
p, c, st, stops, clk = build()
check("J11 geweigerd: onbekend gewrichtsgebaar", p.play_joint("dance")["status"] == "refused" and c.batches == 0)

# pose-bestand met een hoek buiten -90..90 en met ontbrekende servo's
orig_dir = em.POSE_DIR
with tempfile.TemporaryDirectory() as d:
    em.POSE_DIR = d
    good = {str(k): v for k, v in em.load_pose.__globals__["_json"].load(open(os.path.join(orig_dir, "sad_tuck.json")))["servos"].items()}
    bad = dict(good); bad["2"] = 120
    json.dump({"servos": bad}, open(os.path.join(d, "sad_tuck.json"), "w"))
    p, c, st, stops, clk = build(); res = p.play_joint("sad_tuck")
    check("J12 geweigerd: hoek 120 buiten -90..90, niets verstuurd", res["status"] == "refused" and c.batches == 0 and "buiten" in res["reason"])
    short = dict(good); del short["5"]
    json.dump({"servos": short}, open(os.path.join(d, "sad_tuck.json"), "w"))
    p, c, st, stops, clk = build(); res = p.play_joint("sad_tuck")
    check("J13 geweigerd: pose mist een servo, niets verstuurd", res["status"] == "refused" and c.batches == 0)
    os.remove(os.path.join(d, "sad_tuck.json"))
    p, c, st, stops, clk = build(); res = p.play_joint("sad_tuck")
    check("J14 geweigerd: pose-bestand ontbreekt", res["status"] == "refused" and c.batches == 0 and "pose-bestand" in res["reason"])
    # zeer snelle pose (diepe sprong in korte tijd) -> stap/snelheid-limiet
    jg = em.JOINT_GESTURES["sad_tuck"]
    fast = dict(good); json.dump({"servos": fast}, open(os.path.join(d, "sad_tuck.json"), "w"))
    em.JOINT_GESTURES["sad_tuck"] = em.JointGesture("sad_tuck", "snel", 0.5, 0.5, 0.5, "sad_tuck.json")
    p, c, st, stops, clk = build(); res = p.play_joint("sad_tuck")
    check("J15 geweigerd: te snelle beweging (0.5 s voor 54+ graden)", res["status"] == "refused" and "gr/" in res["reason"] and c.batches == 0)
    em.JOINT_GESTURES["sad_tuck"] = jg
em.POSE_DIR = orig_dir

print(f"\n{'ALLES OK' if failures == 0 else f'{failures} FOUT(EN)'}")
sys.exit(1 if failures else 0)
