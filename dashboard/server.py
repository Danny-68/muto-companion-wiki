#!/usr/bin/env python3
"""server.py -- Muto-dashboard. Draait op de Pi, wordt bekeken in een browser (bv. op de 5080-pc, ook op het 7"-scherm).

    python3 dashboard/server.py            # poort 8090
    http://<ip-van-de-pi>:8090

Alleen LEZEN, behalve de camera-schakelaar: het dashboard stuurt de robot nooit aan (geen move/stop/torque).
Camera staat standaard UIT (zie camera_manager.py); beeld wordt nergens opgeslagen.
"""
import json
import os
import socket
import subprocess
import threading
import time
import urllib.request

import psutil
from flask import Flask, Response, jsonify, request, send_from_directory

from camera_manager import CameraManager, WORKER_URL

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = 8090
MUTOD = ("127.0.0.1", 8420)
JETSON = ("192.168.68.86", 8600)
OLLAMA = ("192.168.68.77", 11434)
SERVICES = ("mutod", "muto-voice-listener")
STACK_PROCS = {                       # herkenbare regel in `ps` binnen de container -> label
    "astra_camera_node": "Camera (astra)",
    "ydlidar_ros2_driver_node": "LiDAR",
    "rf2o_laser_odometry_node": "Odometrie (rf2o)",
    "ekf_node": "EKF",
    "yolo_snapshot_sender.py": "YOLO-sender",
    "wander_executor.py": "Wander",
}
LEGS = tuple((f"Poot {n + 1} (servo {3 * n + 1}-{3 * n + 3})", 3 * n + 1) for n in range(6))   # 3 servo's per poot; links/rechts-indeling niet aangenomen


def mutod_state():
    """robot.state uit mutod (alleen lezen). -> dict of {'error': ...}."""
    try:
        with socket.create_connection(MUTOD, timeout=1.5) as s:
            s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": "robot.state", "params": {}}) + "\n").encode())
            line = s.makefile("rb").readline()
        res = json.loads(line).get("result")
        return res if res else {"error": "leeg antwoord"}
    except (OSError, ValueError) as exc:
        return {"error": str(exc)}


def tcp_up(addr, timeout=0.6):
    try:
        socket.create_connection(addr, timeout=timeout).close()
        return True
    except OSError:
        return False


def service_active(name):
    r = subprocess.run(["systemctl", "is-active", name], capture_output=True, text=True, timeout=5)
    return r.stdout.strip()


class Cached:
    """Dure peilingen (docker exec) niet vaker dan elke ttl seconden."""

    def __init__(self, fn, ttl):
        self.fn, self.ttl, self.t, self.val = fn, ttl, 0.0, None
        self.lock = threading.Lock()

    def get(self):
        with self.lock:
            if time.monotonic() - self.t > self.ttl:
                try:
                    self.val = self.fn()
                except Exception as exc:
                    self.val = {"error": str(exc)}
                self.t = time.monotonic()
            return self.val


def stack_procs():
    r = subprocess.run(["docker", "exec", "humble_run", "ps", "-eo", "args"], capture_output=True, text=True, timeout=8)
    if r.returncode != 0:
        return {"container": False, "procs": {}}
    return {"container": True, "procs": {label: any(key in line for line in r.stdout.splitlines()) for key, label in STACK_PROCS.items()}}


def pi_vitals():
    temp = None
    try:
        temp = float(subprocess.run(["vcgencmd", "measure_temp"], capture_output=True, text=True, timeout=2).stdout.split("=")[1].split("'")[0])
    except (OSError, ValueError, IndexError):
        pass
    vm = psutil.virtual_memory()
    return {"temp_c": temp, "cpu_pct": psutil.cpu_percent(interval=None), "mem_pct": vm.percent,
            "uptime_s": int(time.time() - psutil.boot_time())}


def voice_events(n=6):
    """Laatste gebeurtenissen van de voice-listener (die logt alleen gebeurtenissen, geen opgenomen tekst)."""
    r = subprocess.run(["journalctl", "-u", "muto-voice-listener", "-n", "300", "--no-pager", "-o", "short"],
                       capture_output=True, text=True, timeout=5)
    skip = ("whisper_", "ggml_", "Progress", "system_info", "main:")
    lines = [ln for ln in r.stdout.splitlines() if "python[" in ln and not any(s in ln for s in skip)]
    return [ln[7:15] + " " + ln.split("]: ", 1)[-1][:140] for ln in lines[-n:]]      # "Oct 10 16:37:17 ..." -> "16:37:17 <tekst>"


def create_app(camera=None, collectors=None):
    cam = camera or CameraManager()
    c = {"mutod": mutod_state, "stack": Cached(stack_procs, 5).get, "vitals": pi_vitals,
         "voice": Cached(voice_events, 5).get, "jetson": Cached(lambda: tcp_up(JETSON), 5).get,
         "ollama": Cached(lambda: tcp_up(OLLAMA), 5).get,
         "services": Cached(lambda: {s: service_active(s) for s in SERVICES}, 3).get}
    c.update(collectors or {})
    app = Flask(__name__, static_folder=None)
    app.camera = cam

    @app.get("/")
    def index():
        return send_from_directory(os.path.join(HERE, "static"), "index.html")

    @app.get("/api/status")
    def status():
        st = c["mutod"]()
        legs = []
        if "servos" in st:
            for name, first in LEGS:
                legs.append({"name": name, "angles": [st["servos"].get(str(first + i)) for i in range(3)]})
        return jsonify({"time": time.time(), "robot": {k: v for k, v in st.items() if k != "servos"}, "legs": legs,
                        "services": c["services"](), "stack": c["stack"](), "jetson": c["jetson"](), "ollama": c["ollama"](),
                        "pi": c["vitals"](), "voice": c["voice"](), "camera": cam.status()})

    @app.get("/api/camera")
    def camera_get():
        return jsonify(cam.status())

    @app.post("/api/camera")
    def camera_set():
        mode = (request.get_json(silent=True) or {}).get("mode")
        try:
            return jsonify(cam.set_mode(mode))
        except ValueError as exc:
            return jsonify({"error": str(exc)}), 400

    def _closed():
        return jsonify({"error": "camera staat uit of start nog", **cam.status()}), 409

    @app.get("/camera/photo.jpg")
    def photo():
        if not cam.allowed():
            return _closed()
        cam.touch()
        try:
            with urllib.request.urlopen(WORKER_URL + "/latest.jpg", timeout=3) as r:
                return Response(r.read(), mimetype="image/jpeg", headers={"Cache-Control": "no-store"})
        except OSError as exc:
            return jsonify({"error": f"geen beeld: {exc}"}), 503

    @app.get("/camera/stream.mjpg")
    def stream():
        if not cam.allowed() or cam.status()["mode"] != "live":
            return _closed()
        try:
            upstream = urllib.request.urlopen(WORKER_URL + "/stream.mjpg", timeout=5)
        except OSError as exc:
            return jsonify({"error": f"geen stroom: {exc}"}), 503

        def gen():
            try:
                while cam.allowed():              # stopt zodra de camera uit gaat of de tijd om is
                    chunk = upstream.read(4096)
                    if not chunk:
                        break
                    yield chunk
            finally:
                upstream.close()
        return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame", headers={"Cache-Control": "no-store"})

    return app


if __name__ == "__main__":
    import signal
    import sys
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))      # systemctl stop -> de finally hieronder ruimt de camera op
    app = create_app()
    app.camera.recover()
    psutil.cpu_percent(interval=None)
    try:
        app.run(host="0.0.0.0", port=PORT, threaded=True)
    finally:
        app.camera.close()
