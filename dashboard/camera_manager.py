#!/usr/bin/env python3
"""camera_manager.py -- zet de camera van het dashboard UIT / FOTO / LIVE. Standaard UIT.

UIT   : er draait niets voor het dashboard; geen beeld wordt opgevangen.
FOTO  : camera is warm, de pagina haalt op verzoek een foto; schakelt na FOTO_IDLE_S zelf uit.
LIVE  : camera is warm en de pagina toont een stroom; schakelt na LIVE_MAX_S zelf uit.

Eigendom: de astra_camera-driver wordt alleen gestopt als DEZE manager hem zelf gestart heeft. Draait de ROS-stack al
(wander, YOLO), dan blijft de driver bij 'uit' gewoon doorlopen en stopt alleen de dashboard-worker (cam_worker.py).

De Backend is losgekoppeld zodat de logica offline getest kan worden (selftest.py) zonder camera of Docker.
"""
import json
import os
import subprocess
import threading
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
STATE_PATH = "/tmp/dashboard_camera_state.json"     # alleen: heeft de manager astra zelf gestart? (overleeft een server-herstart)
WORKER_URL = "http://127.0.0.1:8091"
FOTO_IDLE_S = 120.0
LIVE_MAX_S = 600.0
START_TIMEOUT_S = 75.0                               # astra koud starten + eerste beeld
MODES = ("off", "foto", "live")

ROS_SETUP = ("source /opt/ros/humble/setup.bash && "
             "source /root/yahboomcar_ros2_ws/software/library_ws_humble/install/setup.bash && "
             "source /root/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash")


def _docker(*args, timeout=20):
    return subprocess.run(["docker", "exec", *args], capture_output=True, text=True, timeout=timeout)


class DockerBackend:
    """Echte backend: astra_camera + cam_worker in de humble_run-container."""

    def preflight(self):
        """Fout-tekst als de camera-USB onvolledig is, anders None. De Astra Pro Plus hoort als TWEE USB-apparaten te
        verschijnen (kleur 2bc5:050f + diepte 2bc5:060f); na sommige reboots komt alleen de eerste op en vindt de
        driver 'Found 0 devices' (muto_stack_restart_bugs, bug 1: fysiek uit- en weer insteken helpt)."""
        out = subprocess.run(["lsusb"], capture_output=True, text=True, timeout=5).stdout
        if "2bc5:050f" not in out:
            return "camera niet gevonden op USB (2bc5:050f ontbreekt): controleer de USB-kabel"
        if "2bc5:060f" not in out:
            return ("camera-USB onvolledig (diepte-onderdeel 2bc5:060f ontbreekt): haal de camerakabel er even uit en "
                    "steek hem weer in, probeer dan opnieuw")
        return None

    def astra_running(self):
        return _docker("humble_run", "pgrep", "-f", "[a]stra_camera_node").returncode == 0

    def start_astra(self):
        _docker("humble_run", "mkdir", "-p", "/run/udev/data")        # bekende container-gap (muto_stack_restart_bugs, bug 1)
        subprocess.run(["docker", "cp", "/run/udev/data/.", "humble_run:/run/udev/data/"], capture_output=True, timeout=20)
        cmd = (f"{ROS_SETUP} && exec ros2 launch astra_camera astro_pro_plus.launch.xml "
               "uvc_product_id:=0x050f depth_registration:=true > /tmp/dash_astra.log 2>&1")
        subprocess.run(["docker", "exec", "-d", "humble_run", "bash", "-c", cmd], capture_output=True, timeout=20)

    def stop_astra(self):
        _docker("humble_run", "pkill", "-9", "-f", "[a]stra_camera_node")
        _docker("humble_run", "pkill", "-f", "[r]os2 launch astra_camera")

    def worker_running(self):
        return _docker("humble_run", "pgrep", "-f", "[d]ash_cam_worker.py").returncode == 0

    def start_worker(self):
        subprocess.run(["docker", "cp", os.path.join(HERE, "cam_worker.py"), "humble_run:/root/dash_cam_worker.py"],
                       capture_output=True, timeout=20)
        cmd = f"{ROS_SETUP} && exec python3 /root/dash_cam_worker.py > /tmp/dash_worker.log 2>&1"
        subprocess.run(["docker", "exec", "-d", "humble_run", "bash", "-c", cmd], capture_output=True, timeout=20)

    def stop_worker(self):
        _docker("humble_run", "pkill", "-f", "[d]ash_cam_worker.py")

    def has_frame(self):
        try:
            with urllib.request.urlopen(WORKER_URL + "/health", timeout=1.5) as r:
                return bool(json.load(r).get("has_frame"))
        except Exception:
            return False


class CameraManager:
    def __init__(self, backend=None, clock=time.monotonic, state_path=STATE_PATH, threaded=True,
                 foto_idle_s=FOTO_IDLE_S, live_max_s=LIVE_MAX_S, start_timeout_s=START_TIMEOUT_S, poll_s=1.0):
        self.be = backend or DockerBackend()
        self.clock, self.state_path, self.threaded, self.poll_s = clock, state_path, threaded, poll_s
        self.foto_idle_s, self.live_max_s, self.start_timeout_s = foto_idle_s, live_max_s, start_timeout_s
        self.mode = "off"                 # gevraagd
        self.phase = "uit"                # uit | starten | klaar | fout
        self.message = ""
        self.deadline = None
        self.started_astra = self._load_owner()
        self._lock = threading.RLock()
        self._gen = 0                     # elke moduswissel verhoogt dit; een oude opstart-thread ziet dat en stopt

    # -- eigendom van astra (alleen dit bewaren we, geen beeld) -------------------------------------
    def _load_owner(self):
        try:
            with open(self.state_path) as f:
                return bool(json.load(f).get("started_astra"))
        except (OSError, ValueError):
            return False

    def _save_owner(self):
        try:
            with open(self.state_path, "w") as f:
                json.dump({"started_astra": self.started_astra}, f)
        except OSError:
            pass

    # -- publieke interface -------------------------------------------------------------------------
    def status(self):
        with self._lock:
            self._expire()
            left = None if self.deadline is None else max(0, int(self.deadline - self.clock()))
            return {"mode": self.mode, "phase": self.phase, "message": self.message, "seconds_left": left}

    def allowed(self):
        """True als beeld uitgeleverd mag worden (modus aan EN klaar)."""
        with self._lock:
            self._expire()
            return self.mode != "off" and self.phase == "klaar"

    def touch(self):
        """Gebruik van de camera (foto gevraagd) verlengt de FOTO-tijd."""
        with self._lock:
            if self.mode == "foto" and self.phase == "klaar":
                self.deadline = self.clock() + self.foto_idle_s

    def set_mode(self, mode):
        if mode not in MODES:
            raise ValueError(f"modus moet een van {MODES} zijn")
        with self._lock:
            self._gen += 1
            gen = self._gen
            if mode == "off":
                self._shutdown("uit")
                return self.status()
            self.mode, self.phase, self.message, self.deadline = mode, "starten", "camera start...", None
        if self.threaded:
            threading.Thread(target=self._bring_up, args=(mode, gen), daemon=True).start()
        else:
            self._bring_up(mode, gen)
        return self.status()

    def close(self):
        with self._lock:
            self._gen += 1
            self._shutdown("uit")

    def recover(self):
        """Bij het opstarten van het dashboard: een astra/worker die een eerdere (gecrashte) run zelf startte opruimen.
        Draait de ROS-stack zelf astra (started_astra is dan False), dan blijft die ongemoeid."""
        with self._lock:
            if self.started_astra:
                self._shutdown("opgeruimd na herstart")

    # -- intern -------------------------------------------------------------------------------------
    def _expire(self):
        if self.mode != "off" and self.phase == "klaar" and self.deadline is not None and self.clock() >= self.deadline:
            self._gen += 1
            self._shutdown("automatisch uitgeschakeld (tijd om)")

    def _shutdown(self, message):
        """Stopt wat wij gestart hebben. Bij een mislukte stop wordt het eigendom NIET gewist (opruimen kan opnieuw)."""
        self.mode, self.deadline = "off", None
        errors = []
        try:
            self.be.stop_worker()
        except Exception as exc:
            errors.append(f"worker: {exc}")
        if self.started_astra:
            try:
                self.be.stop_astra()
                self.started_astra = False
                self._save_owner()
            except Exception as exc:
                errors.append(f"astra: {exc}")
        self.phase = "fout" if errors else "uit"
        self.message = ("stoppen mislukt: " + "; ".join(errors)) if errors else message

    def _bring_up(self, mode, gen):
        try:
            if not self.be.astra_running():
                problem = self.be.preflight() if hasattr(self.be, "preflight") else None
                if problem:
                    raise RuntimeError(problem)       # voor er iets gestart wordt: snel en duidelijk falen
                with self._lock:
                    if gen != self._gen:
                        return
                    self.started_astra = True        # eerst vastleggen, dan starten: een crash laat dan geen wees achter
                    self._save_owner()
                self.be.start_astra()
            if not self.be.worker_running():
                with self._lock:
                    if gen != self._gen:
                        return
                self.be.start_worker()
            t_end = self.clock() + self.start_timeout_s
            while not self.be.has_frame():
                with self._lock:
                    if gen != self._gen:
                        return
                if self.clock() > t_end:
                    raise TimeoutError(f"geen beeld binnen {self.start_timeout_s:.0f} s")
                time.sleep(self.poll_s)
        except Exception as exc:
            with self._lock:
                if gen != self._gen:
                    return
                self._shutdown("")
                self.phase, self.message = "fout", f"camera starten mislukt: {exc}"
            return
        with self._lock:
            if gen != self._gen:
                return
            self.phase, self.message = "klaar", ""
            self.deadline = self.clock() + (self.live_max_s if mode == "live" else self.foto_idle_s)
