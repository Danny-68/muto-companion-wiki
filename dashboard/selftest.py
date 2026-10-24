#!/usr/bin/env python3
"""selftest.py -- offline logictest van het dashboard: geen camera, geen Docker, geen robot.

    cd /home/pi/dashboard && python3 selftest.py
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera_manager import CameraManager   # noqa: E402
from server import create_app               # noqa: E402

failures = 0


def check(name, cond):
    global failures
    print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
    failures += 0 if cond else 1


class FakeBackend:
    def __init__(self, astra=False, frame_after=0, frame_ever=True):
        self.astra, self.worker = astra, False
        self.calls = []
        self.polls, self.frame_after, self.frame_ever = 0, frame_after, frame_ever

    def astra_running(self):
        return self.astra

    def start_astra(self):
        self.calls.append("start_astra"); self.astra = True

    def stop_astra(self):
        self.calls.append("stop_astra"); self.astra = False

    def worker_running(self):
        return self.worker

    def start_worker(self):
        self.calls.append("start_worker"); self.worker = True

    def stop_worker(self):
        self.calls.append("stop_worker"); self.worker = False

    def has_frame(self):
        self.polls += 1
        return self.frame_ever and self.polls > self.frame_after


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def mk(be, clock=None, **kw):
    d = tempfile.mkdtemp()
    return CameraManager(backend=be, clock=clock or Clock(), state_path=os.path.join(d, "s.json"), threaded=False, poll_s=0.0, **kw)


# 1 standaard UIT, en het aanmaken raakt de backend niet aan
be = FakeBackend()
m = mk(be)
check("1 standaard uit, backend onaangeroerd", m.status()["mode"] == "off" and m.status()["phase"] == "uit" and be.calls == [] and not m.allowed())

# 2 foto: astra + worker gestart, beeld toegestaan, deadline gezet
m.set_mode("foto")
st = m.status()
check("2 foto -> klaar, astra+worker gestart door ons", st["phase"] == "klaar" and be.calls == ["start_astra", "start_worker"] and m.started_astra and m.allowed())
check("2b foto-timer = FOTO_IDLE_S (120 s)", st["seconds_left"] == 120)

# 3 uit: alles wat wij startten wordt gestopt
m.set_mode("off")
check("3 uit stopt worker en astra (wij startten die)", be.calls[-2:] == ["stop_worker", "stop_astra"] and not be.astra and not m.started_astra and not m.allowed())

# 4 astra draaide al (ROS-stack): uit laat astra met rust
be = FakeBackend(astra=True)
m = mk(be)
m.set_mode("live"); m.set_mode("off")
check("4 astra was al aan: wordt NIET gestopt, alleen de worker", "start_astra" not in be.calls and "stop_astra" not in be.calls and be.calls == ["start_worker", "stop_worker"] and be.astra)

# 5 automatisch uit na de tijd
be, clk = FakeBackend(), Clock()
m = mk(be, clk, live_max_s=600)
m.set_mode("live")
clk.t += 599
check("5a live nog toegestaan na 599 s", m.allowed())
clk.t += 2
check("5b live automatisch uit na 600 s en opgeruimd", not m.allowed() and m.status()["mode"] == "off" and "stop_astra" in be.calls and "tijd" in m.status()["message"])

# 6 foto-gebruik verlengt de timer
be, clk = FakeBackend(), Clock()
m = mk(be, clk)
m.set_mode("foto"); clk.t += 100; m.touch()
check("6 touch verlengt foto-timer naar 120 s", m.status()["seconds_left"] == 120)

# 7 geen beeld binnen timeout -> fout + alles opgeruimd
be, clk = FakeBackend(frame_ever=False), Clock()
m = mk(be, clk, start_timeout_s=3)
sleep_clock = lambda: None  # noqa: E731
import camera_manager as cmod  # noqa: E402
cmod.time.sleep = lambda s: setattr(clk, "t", clk.t + 1.0)     # elke poll kost 1 s gesimuleerde tijd
m.set_mode("foto")
st = m.status()
check("7 geen beeld -> fout, uit, astra+worker opgeruimd", st["phase"] == "fout" and st["mode"] == "off" and not be.astra and not be.worker and "mislukt" in st["message"])
check("7b bij fout geen beeld uitgeleverd", not m.allowed())

# 8 stop mislukt -> fout, eigendom blijft zodat opruimen later kan
class BadStop(FakeBackend):
    def stop_astra(self):
        raise RuntimeError("docker weg")


be = BadStop()
m = mk(be)
m.set_mode("foto"); m.set_mode("off")
check("8 mislukte stop: fout gemeld en eigendom bewaard", m.status()["phase"] == "fout" and m.started_astra and "docker weg" in m.status()["message"])

# 9 eigendom overleeft een herstart van de server
be = FakeBackend()
d = tempfile.mkdtemp(); path = os.path.join(d, "s.json")
m1 = CameraManager(backend=be, clock=Clock(), state_path=path, threaded=False, poll_s=0.0)
m1.set_mode("foto")
m2 = CameraManager(backend=FakeBackend(astra=True), clock=Clock(), state_path=path, threaded=False)
check("9 nieuw proces weet dat astra van het dashboard is", m2.started_astra is True)

# 10 ongeldige modus
try:
    mk(FakeBackend()).set_mode("stream"); check("10 ongeldige modus geweigerd", False)
except ValueError:
    check("10 ongeldige modus geweigerd", True)

# 11 HTTP-laag: beeld geweigerd als de camera uit staat
be = FakeBackend()
m = mk(be)
fake = {"mutod": lambda: {"mode": "wander", "servos": {str(i): i for i in range(1, 19)}, "safety": {"deadman_active": True}, "loop": {"hz": 25, "missed": 0}},
        "stack": lambda: {"container": True, "procs": {"Camera (astra)": False}}, "vitals": lambda: {"temp_c": 40.0, "cpu_pct": 5.0, "mem_pct": 10.0, "uptime_s": 99},
        "voice": lambda: ["x"], "jetson": lambda: True, "ollama": lambda: False, "services": lambda: {"mutod": "active"}}
app = create_app(camera=m, collectors=fake)
cl = app.test_client()
check("11a foto geweigerd (409) als camera uit", cl.get("/camera/photo.jpg").status_code == 409)
check("11b stream geweigerd (409) als camera uit", cl.get("/camera/stream.mjpg").status_code == 409)
check("11c geen astra/worker gestart door die verzoeken", be.calls == [])
r = cl.get("/api/status").get_json()
check("11d /api/status: 6 poten x 3 hoeken, camera uit", len(r["legs"]) == 6 and r["legs"][5]["angles"] == [16, 17, 18] and r["camera"]["mode"] == "off")
check("11e POST modus 'live' zonder toegestane waarde -> 400", cl.post("/api/camera", json={"mode": "x"}).status_code == 400)
check("11f startpagina bestaat", cl.get("/").status_code == 200)
st = cl.post("/api/camera", json={"mode": "live"}).get_json()
check("11g POST live -> klaar (fake backend)", st["mode"] == "live" and st["phase"] == "klaar")
check("11h foto in LIVE-modus bereikbaar maar stream-pad vraagt de worker (503 want geen echte worker)", cl.get("/camera/stream.mjpg").status_code == 503)
cl.post("/api/camera", json={"mode": "off"})
check("11i na uit weer 409", cl.get("/camera/stream.mjpg").status_code == 409)

# 13 recover: wees van een gecrashte run (eigendom bewaard) wordt opgeruimd; ROS-eigen astra niet
d = tempfile.mkdtemp(); path = os.path.join(d, "s.json")
CameraManager(backend=FakeBackend(), clock=Clock(), state_path=path, threaded=False, poll_s=0.0).set_mode("foto")   # crash: geen close()
be = FakeBackend(astra=True)
m = CameraManager(backend=be, clock=Clock(), state_path=path, threaded=False)
m.recover()
check("13 recover ruimt wees-astra op", "stop_astra" in be.calls and not be.astra and not m.started_astra)
be = FakeBackend(astra=True)
mk(be).recover()
check("13b recover laat ROS-eigen astra met rust", be.calls == [] and be.astra)

# 12 preflight: onvolledige camera-USB -> direct duidelijke fout, er wordt niets gestart
class NoDepth(FakeBackend):
    def preflight(self):
        return "camera-USB onvolledig (diepte-onderdeel 2bc5:060f ontbreekt)"


be = NoDepth()
m = mk(be)
m.set_mode("live")
st = m.status()
check("12 preflight faalt: fout met uitleg, niets gestart, niet 'eigenaar'", st["phase"] == "fout" and "2bc5:060f" in st["message"] and "start_astra" not in be.calls and "start_worker" not in be.calls and not m.started_astra)
be = NoDepth(astra=True)
m = mk(be)
m.set_mode("live")
check("12b astra draait al: preflight overgeslagen, camera werkt", m.status()["phase"] == "klaar")

print(f"\n{'ALLES OK' if failures == 0 else f'{failures} FOUT(EN)'}")
sys.exit(1 if failures else 0)
