#!/usr/bin/env python3
"""
phoenix_driver.py — Nav2-bewegingsbackend op basis van PhoenixGait (tripod-only)
i.p.v. de STM32-firmware-gait (0x12-0x17) die muto_driver_fixed.py aanstuurt.

Vervangt muto_driver_fixed.py NIET — dat bestand blijft intact als terugval-
optie. Dit is een apart te starten/stoppen ROS2-node die op hetzelfde topic
('cmd_vel', gevoed via de bestaande `ros2 run topic_tools relay /cmd_vel_nav
/cmd_vel`) abonneert, zodat de rest van de Nav2-stack ongewijzigd blijft.

Nog NIET in de Nav2-launch-keten gehaakt — dit bestand is voor stap 1
(zelfstandig bouwen en los testen), per expliciete instructie.

--------------------------------------------------------------------------
KALIBRATIE-STATUS — zie ook PROBLEMS.md:

  MAX_LINEAR_SPEED_MPS    — geschat uit gemeten ~9.5cm/cyclus bij
                             cycle_time_s=1.6s (phoenix_yaw_drift_test.py,
                             10 aug 2026). Nooit apart gevalideerd bij
                             gedeeltelijke (niet-volle) snelheid.
  MAX_ANGULAR_SPEED_RADPS — HERKALIBREERD 12 sep 2026 via /imu_stm32
                             (onboard STM32-IMU, niet de externe ICM20948 --
                             zie muto_amcl_localization_procedure-memory over
                             onbetrouwbare externe IMU) met phoenix_driver.py
                             zelf als bewegingsbron (n=5, vaste duren 5/5/8/8/8s):
                             0.1290, 0.1275, 0.1297, 0.1240, 0.1273 rad/s --
                             zeer consistent. Gemiddelde 0.1275 rad/s.
                             De vorige 10-aug-waarde (0.055 rad/s, via de
                             externe IMU) bleek ~2.3x te laag: ontdekt doordat
                             een 2-cirkel-localisatie-spin (op basis van de
                             oude waarde becijferd op ~256s) in de praktijk
                             beduidend meer dan 4 volle rotaties bleek te
                             maken. Les: de externe IMU faalde hier niet
                             alleen bij linksom-draaien (eerdere bevinding),
                             maar leverde blijkbaar ook een verkeerde snelheid
                             op in deze eerdere kalibratie -- de onboard
                             STM32-IMU is nu de vertrouwde bron voor dit soort
                             metingen.
--------------------------------------------------------------------------
"""
import json
import math
import os
import socket
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool

sys.path.insert(0, '/root')
from phoenix_gait import PhoenixGait, HardwareInterface, GAITS, NEUTRAL_POS, ease, apply_neutral_adjust
from mutod_client import MutodClient, MutodSerialShim

# 22 nov 2026: voetcontact-compensatie (optioneel, env PHOENIX_CONTACT=1). De schakelaars worden op de HOST gelezen door
# contactd.py (de container heeft geen GPIO-bibliotheek); hier komen alleen de standen binnen. Zonder verse standen: open-loop.
try:
    from contact_compensator import ContactCompensator
except ImportError:
    ContactCompensator = None
try:
    from stance_holder import StanceHolder, HOLD_PERIOD_S
except ImportError:
    StanceHolder = None
try:
    from imu_leveler import ImuLeveler
except ImportError:
    ImuLeveler = None
IMU_FAST_HZ = 15.0            # 29 nov 2026: snelle IMU-uitlezing (eigen thread en eigen verbinding, los van de gait-lus)
IMU_REF_WINDOW_S = 1.0        # referentie = gemiddelde van de laatste seconde stilstand
CONTACT_LEGS = {0: 'RF', 1: 'RM', 2: 'RR', 3: 'LR', 4: 'LM', 5: 'LF'}   # poot-index in PhoenixGait -> naam in contactd
# Hoogte (mm) boven de belaste stand waarop elke schakelaar al sluit: MEDIAAN van 5 metingen op 28 nov 2026
# (foot_contact_legs.py). De compensator trekt dit van de gemeten landingshoogte af.
# LET OP RM: sloot 0 van de 5 keer binnen sta-hoek + 1 stap (eerder 1x op 0,7 mm): sluit pas onder (veel) belasting, dus
# onbetrouwbaar tot de schakelaar bijgesteld is; offset 0.
# LM opnieuw gemeten op 29 nov 2026, na het vlak zetten via de STM32-kalibratie: mediaan 2,5 mm (5x: 2,5-3,3; was 4,1).
SWITCH_OFFSET_MM = {'LF': 0.7, 'LM': 2.5, 'LR': 3.3, 'RF': 0.7, 'RM': 5.0, 'RR': 12.6}
# 28 nov 2026: correctie van de neutrale voetpositie per poot-index (radiaal_mm, z_mm), zie phoenix_gait.apply_neutral_adjust.
# RM 4 mm lager omdat zijn schakelaar anders niet sluit (na verlagen sluit hij ~5 mm boven de nieuwe stand: offset 5.0).
# LM had hier 17 mm radiaal; sinds 29 nov 2026 zit die voethelling BLIJVEND in de STM32-kalibratie (servo 14: -31 -> 3,
# servo 15: -75 -> 5, user: "D is goed"), dus hier niet nog eens (dubbel). Terugzetten: servo_calibrate.py restore --go.
# Uitzetten (bv. voor een vergelijking) met PHOENIX_NO_CALIB=1; dan hoort bij RM ook offset 0.
NEUTRAL_ADJUST_MM = {1: (0.0, -4.0)}
CONTACT_STALE_S = 0.25

SERIAL_PORT = '/dev/myserial'  # nog gebruikt in commentaar/logs; de daadwerkelijke
                                # verbinding loopt nu via mutod (MUTOD_HOST/MUTOD_PORT)
MUTOD_HOST = '127.0.0.1'
MUTOD_PORT = 8420

# STM32-onboard-yaw (zelfde protocol als robot_bridge.py, "stabiel binnen
# ~0.1 graden in rust", bewezen betrouwbaar voor rotatie -- i.t.t. rf2o, dat
# op 11 aug 2026 een consistente ~2.4-2.8x overschatting bleek te geven
# tijdens draaien, zie PROBLEMS.md). Loopt sinds de mutod-koppeling (11 sep
# 2026) via mutod's read_attitude-op i.p.v. een eigen raw serial-read -- mutod
# is nu de enige eigenaar van /dev/myserial, dus geen eigen verbinding meer.
# LET OP (11 aug 2026, nog steeds relevant): op 10Hz interfereerde dit
# merkbaar met de servo-aansturing op dezelfde seriele poort -- gebruiker zag
# nog maar "heel weinig" beweging. Verlaagd naar 2Hz. mutod's eigen
# achtergrond-telemetrie (read_all_angles) valt om dezelfde reden terug naar
# 2Hz zodra er bewegingscommando's binnenkomen, zie mutod/daemon.py.
STM32_IMU_HZ = 2
HZ = 50
DT = 1.0 / HZ

# -- zie "KALIBRATIE-STATUS" hierboven --
MAX_LINEAR_SPEED_MPS = 0.0594
MAX_ANGULAR_SPEED_RADPS = 0.1275  # herkalibreerd 12 sep 2026, n=5, zie boven

CMD_TIMEOUT_S = 5.0  # zelfde als de huidige live waarde in muto_driver_fixed.py
CMD_DEADBAND = 0.02  # onder deze genormaliseerde waarde tellen we als "stil"
DECEL_DURATION_S = 1.0
NEUTRAL_DURATION_S = 1.0  # TEST 11 aug 2026: 0.3s (3x sneller) geprobeerd om de
                          # ~15-25s fysieke naslinger te verkorten -- geen
                          # aantoonbaar effect (settle_curve_test.py, zelfde
                          # convergentietijd), teruggezet naar 1.0s.
# Live Nav2-test (10 aug 2026) toonde dat de controller vaak kort onder de
# deadband duikt tijdens normale bijsturing (~elke 2.5-3s een dip) -- zonder
# debounce triggerde dat elke keer de volledige (2s, blokkerende) stop-
# sequentie, waardoor de robot nooit vooruitkwam. Pas als "stil" langer dan
# deze tijd aanhoudt, behandelen we het als een echte stop.
STOP_DEBOUNCE_S = 0.5

# Na een stop blijft het lichaam ~15-25s fysiek naslingeren (dempende
# oscillatie, bevestigd via settle_curve_test.py, zie PROBLEMS.md) -- twee
# pogingen om de stopsequentie zelf te versnellen/verzachten gaven geen
# aantoonbaar effect. In plaats daarvan: een "pose_settling"-vlag publiceren
# zodat AMCL/Nav2 de pose in dit venster als verhoogd-onzeker kan behandelen
# i.p.v. te wachten op een kortere naslinger die niet blijkt te bestaan.
# 24s is empirisch bepaald: bij alle drie geteste settle-curves was de
# afwijking vanaf 24s consistent binnen 2-6%, terwijl 18-21s nog een
# aangetoonde terugval liet zien.
SETTLING_DURATION_S = 24.0



class ContactClient(threading.Thread):
    """Vraagt contactd (host, 127.0.0.1:8421) 100x/s om de standen. snapshot() geeft {poot-index: True/False} of None als de
    gegevens ontbreken of ouder zijn dan CONTACT_STALE_S (dan loopt de gait open-loop)."""

    def __init__(self, host='127.0.0.1', port=8421, hz=100.0):
        super().__init__(daemon=True)
        self.host, self.port, self.period = host, port, 1.0 / hz
        self._lock = threading.Lock()
        self._data, self._t = None, 0.0
        self._halt = threading.Event()

    def run(self):
        sock, rfile = None, None
        while not self._halt.is_set():
            try:
                if sock is None:
                    sock = socket.create_connection((self.host, self.port), timeout=1.0)
                    rfile = sock.makefile('rb')
                sock.sendall(b'get\n')
                resp = json.loads(rfile.readline())
                with self._lock:
                    self._data, self._t = (None if 'error' in resp else resp), time.monotonic()
            except (OSError, ValueError):
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
                sock, rfile = None, None
                with self._lock:
                    self._data = None
                time.sleep(0.5)
                continue
            time.sleep(self.period)

    def snapshot(self):
        with self._lock:
            d, t = self._data, self._t
        if d is None or time.monotonic() - t > CONTACT_STALE_S or d.get('age_ms', 1e9) > CONTACT_STALE_S * 1000:
            return None
        return {leg: bool(d.get(name)) for leg, name in CONTACT_LEGS.items() if name in d}

    def stop(self):
        self._halt.set()


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _require_mutod():
    """mutod is sinds 11 sep 2026 de enige eigenaar van /dev/myserial (Fase 1
    briefing §2, architectuurbeslissing 1) -- phoenix_driver.py opent de
    seriele poort niet meer zelf en stopt ook app_muto.py niet meer zelf
    (dat was voor de mutod-koppeling nodig, zie git-historie van dit bestand).
    In plaats daarvan: fail loud als mutod niet bereikbaar is, i.p.v. een
    tweede proces de poort te laten grijpen."""
    import socket as _socket
    try:
        with _socket.create_connection((MUTOD_HOST, MUTOD_PORT), timeout=2.0):
            pass
    except OSError as exc:
        print(
            f"[FOUT] mutod niet bereikbaar op {MUTOD_HOST}:{MUTOD_PORT} ({exc}). "
            f"Start eerst mutod (python3 -m mutod.daemon op de Pi-host) -- "
            f"phoenix_driver.py opent /dev/myserial niet meer zelf."
        )
        sys.exit(1)


class ImuReader(threading.Thread):
    """Leest roll/pitch IMU_FAST_HZ keer per seconde via een EIGEN mutod-verbinding. latest() = (ouderdom_s, roll, pitch) of None;
    reference() = gemiddelde (roll, pitch) van de laatste IMU_REF_WINDOW_S, of None bij minder dan 5 metingen."""
    def __init__(self, client, hz=IMU_FAST_HZ):
        super().__init__(daemon=True)
        self.client, self.period = client, 1.0 / hz
        self._halt = threading.Event()
        self._latest = None
        self._recent = []
        self._guard = threading.Lock()
        self.on_sample = None          # optioneel: functie(t_unix, roll, pitch), voor het logbestand
        self.errors = 0

    def run(self):
        while not self._halt.is_set():
            a = time.monotonic()
            try:
                r = self.client.read_attitude()
                roll, pitch = r['roll_deg'], r['pitch_deg']
                with self._guard:
                    self._latest = (a, roll, pitch)
                    self._recent = [s for s in self._recent if a - s[0] <= IMU_REF_WINDOW_S] + [(a, roll, pitch)]
                if self.on_sample is not None:
                    self.on_sample(time.time(), roll, pitch)
            except (ConnectionError, RuntimeError, KeyError, ValueError, OSError):
                self.errors += 1
            self._halt.wait(max(0.0, self.period - (time.monotonic() - a)))

    def latest(self):
        with self._guard:
            s = self._latest
        return None if s is None else (time.monotonic() - s[0], s[1], s[2])

    def reference(self):
        now = time.monotonic()
        with self._guard:
            s = [x for x in self._recent if now - x[0] <= IMU_REF_WINDOW_S]
        if len(s) < 5:
            return None
        return (sum(x[1] for x in s) / len(s), sum(x[2] for x in s) / len(s))

    def stop(self):
        self._halt.set()
        if self.is_alive():
            self.join(timeout=2.5)


class PhoenixDriver(Node):
    def __init__(self):
        super().__init__('phoenix_driver')
        self._lock = threading.Lock()

        self.mutod = MutodClient(MUTOD_HOST, MUTOD_PORT)
        if os.environ.get('PHOENIX_NO_CALIB') != '1':
            apply_neutral_adjust(NEUTRAL_ADJUST_MM)
            self.get_logger().info(f'poot-correctie actief (index: radiaal, z mm): {NEUTRAL_ADJUST_MM}')
        else:
            SWITCH_OFFSET_MM['RM'] = 0.0
            self.get_logger().info('poot-correctie UIT (PHOENIX_NO_CALIB=1)')
        shim = MutodSerialShim(self.mutod)
        # 29 nov 2026: sta-stand vasthouden (optioneel, env PHOENIX_HOLD=1), zie stance_holder.py. Dan niet 1 s wachten na de eerste
        # stand: de deadman van mutod (0,6 s) zou intussen drie poten al terugzetten.
        hold = os.environ.get('PHOENIX_HOLD') == '1' and StanceHolder is not None
        self.holder = None
        self.iface = HardwareInterface(exec_time_ms=18, ser=shim, settle_s=0.2 if hold else 1.0)
        self.engine = PhoenixGait()
        self.gait = GAITS['tripod']  # UITSLUITEND tripod, per expliciete eis
        self.contacts = None
        self._clog = self._alog = None
        if os.environ.get('PHOENIX_CONTACT') == '1':
            if ContactCompensator is None:
                self.get_logger().error('PHOENIX_CONTACT=1 maar contact_compensator.py ontbreekt: open-loop')
            else:
                search = os.environ.get('PHOENIX_SEARCH') == '1'      # 29 nov 2026: zwevende voet laten zoeken, standaard uit
                self.engine.comp = ContactCompensator(CONTACT_LEGS.keys(),
                                                      {i: SWITCH_OFFSET_MM[n] for i, n in CONTACT_LEGS.items()}, search=search)
                if search:
                    self.get_logger().info('zoeken van zwevende voeten AAN')
                self.contacts = ContactClient()
                self.contacts.start()
                self.get_logger().info('contact-compensatie AAN (alle zes poten via contactd; zonder verse standen: open-loop)')
        _ld = os.environ.get('PHOENIX_LOG_DIR')
        if _ld:
            os.makedirs(_ld, exist_ok=True)
            self._clog = open(os.path.join(_ld, 'compensatie.csv'), 'w')
            self._clog.write('t_unix,' + ','.join(f'{n}_geland,{n}_hold_mm,{n}_contact' for n in CONTACT_LEGS.values()) + ','
                             + ','.join(f'{n}_zwaai,{n}_vroeg,{n}_cmd_mm' for n in CONTACT_LEGS.values()) + ','
                             + ','.join(f'{n}_zoek_mm' for n in CONTACT_LEGS.values()) + '\n')
            self._alog = open(os.path.join(_ld, 'kanteling.csv'), 'w')
            self._alog.write('t_unix,roll_deg,pitch_deg,yaw_deg\n')
        # 22 nov 2026: voethoogte van de zwaaibeweging instelbaar via PHOENIX_LIFT_MM (begrensd 20..70 mm; zonder variabele blijft
        # de 40 mm van TRIPOD). GAITS['tripod'] is een gedeeld object: alleen in DIT proces aangepast. Let op: de snelheids-
        # afhankelijke lift-schaal die foot_targets() teruggeeft wordt hier niet gebruikt, de hoogte is dus altijd de volle waarde.
        _lift = os.environ.get('PHOENIX_LIFT_MM')
        if _lift:
            self.gait.lift_height = clamp(float(_lift), 20.0, 70.0)
            self.get_logger().info(f'lift_height = {self.gait.lift_height:.0f} mm (PHOENIX_LIFT_MM)')

        # 29 nov 2026: IMU-waterpas (env PHOENIX_LEVEL=1, standaard uit) en/of alleen snel loggen (env PHOENIX_IMU_LOG=1).
        self.leveler = self.imu_reader = self._ilog = None
        want_level = os.environ.get('PHOENIX_LEVEL') == '1'
        if want_level and ImuLeveler is None:
            self.get_logger().error('PHOENIX_LEVEL=1 maar imu_leveler.py ontbreekt: geen waterpas')
            want_level = False
        if want_level or os.environ.get('PHOENIX_IMU_LOG') == '1':
            self.imu_reader = ImuReader(MutodClient(MUTOD_HOST, MUTOD_PORT))
            if want_level:
                self.leveler = ImuLeveler([(p[0], p[1]) for p in NEUTRAL_POS])
                self.get_logger().info('IMU-waterpas AAN (referentie = stand vlak voor het lopen)')
                if os.environ.get('PHOENIX_HOLD') != '1':
                    self.get_logger().warn('waterpas zonder PHOENIX_HOLD: de beginstand staat dan scheef')
            if _ld:
                self._ilog = open(os.path.join(_ld, 'imu_snel.csv'), 'w')
                self._ilog.write('t_unix,roll_deg,pitch_deg,ref_roll,ref_pitch,corr_roll,corr_pitch\n')
                self.imu_reader.on_sample = self._log_imu
            self.imu_reader.start()

        self.travel_x = 0.0
        self.travel_y = 0.0  # Fase 6 (12 sep 2026): zijwaarts, zie cb()/PROBLEMS.md-noot hieronder
        self.rotate = 0.0
        self.target_speed = 0.0
        self.state = 'idle'  # 'idle' | 'moving'
        self.global_phase = 0.0
        self.last_cmd = self.get_clock().now()
        self.zero_since = None
        self.settling_until = None  # None = niet aan het naslingeren; anders rclpy.Time

        self.sub = self.create_subscription(Twist, 'cmd_vel', self.cb, 10)
        self.create_timer(0.3, self.timeout_check)
        self.create_timer(DT, self._step)
        if os.environ.get('PHOENIX_HOLD') == '1' and StanceHolder is None:
            self.get_logger().error('PHOENIX_HOLD=1 maar stance_holder.py ontbreekt: sta-stand wordt niet vastgehouden')

        self.imu_pub = self.create_publisher(Imu, 'imu_stm32', 10)
        self.create_timer(1.0 / STM32_IMU_HZ, self._publish_stm32_yaw)

        self.settling_pub = self.create_publisher(Bool, 'pose_settling', 10)
        self.create_timer(0.5, self._publish_settling)
        if hold:
            self.holder = StanceHolder(self._stop_epoch, lambda: self.iface.send(list(NEUTRAL_POS), force=True),
                                       self.get_logger().info)
            if self.holder.arm():
                self.holder.tick(True)
                self.create_timer(HOLD_PERIOD_S, self._hold_tick)
                self.get_logger().info('sta-stand vasthouden AAN (stopt na een stopopdracht; mutods deadman blijft actief)')
            else:
                self.holder = None
        self.get_logger().info(
            'Phoenix driver gestart (tripod-only, PhoenixGait i.p.v. STM32-firmware-gait)')

    def _log_imu(self, t, roll, pitch):
        lv = self.leveler
        ref = lv.ref if lv is not None and lv.ref is not None else ('', '')
        corr = lv.corr if lv is not None else ('', '')
        self._ilog.write(','.join(map(str, [f'{t:.3f}', roll, pitch, ref[0], ref[1], corr[0], corr[1]])) + '\n')
        self._ilog.flush()

    def _level(self, positions):
        """Past de waterpas-correctie toe (alleen met PHOENIX_LEVEL=1; anders onveranderd)."""
        if self.leveler is None:
            return positions
        return self.leveler.apply(positions, NEUTRAL_POS, DT, self.imu_reader.latest())

    def _stop_epoch(self):
        r = self.mutod.send_command({'jsonrpc': '2.0', 'id': 1, 'method': 'robot.state'})
        return r['result']['safety']['stop_epoch']

    def _hold_tick(self):
        try:
            self.holder.tick(self.state == 'idle')
        except (ConnectionError, RuntimeError) as exc:
            self.get_logger().warn(f'sta-stand sturen mislukt: {exc}', throttle_duration_sec=5.0)

    def cb(self, msg):
        self.last_cmd = self.get_clock().now()
        with self._lock:
            travel_x = clamp(msg.linear.x / MAX_LINEAR_SPEED_MPS, -1.0, 1.0)
            # Fase 6 (12 sep 2026): PhoenixGait.foot_targets() had al een losse
            # travel_z-as (zie de engine's eigen _foot_delta()) die tot nu toe
            # altijd hardcoded op 0.0 stond -- linear.y werd nooit gelezen. Geen
            # eigen laterale snelheidskalibratie beschikbaar; hergebruikt
            # voorlopig dezelfde MAX_LINEAR_SPEED_MPS als vooruit/achteruit,
            # tot een echte meting anders uitwijst.
            # Teken-conventie FYSIEK GEVERIFIEERD (12 sep 2026, phoenix_sideways_
            # test.py, direction=pos/travel_z=+1 -> robot-eigen RECHTS). Dat is
            # het omgekeerde van de standaard ROS-conventie (linear.y>0 = links)
            # -- daarom hier een expliciete min, zodat cmd_vel.linear.y wél de
            # standaard conventie volgt: linear.y>0 -> travel_z<0 -> robot-links.
            travel_y = clamp(-msg.linear.y / MAX_LINEAR_SPEED_MPS, -1.0, 1.0)
            rotate = clamp(msg.angular.z / MAX_ANGULAR_SPEED_RADPS, -1.0, 1.0)
            want_moving = (
                abs(travel_x) > CMD_DEADBAND or abs(travel_y) > CMD_DEADBAND or abs(rotate) > CMD_DEADBAND
            )
            self.travel_x = travel_x
            self.travel_y = travel_y
            self.rotate = rotate
            if want_moving:
                self.zero_since = None
                if self.state == 'idle':
                    self.state = 'moving'
                    self.target_speed = 1.0
                    if self.holder is not None:      # nieuwe loopopdracht: stop_epoch opnieuw vastleggen
                        self.holder.arm()
                    if self.leveler is not None:     # referentie = hoe hij nu (stilstaand) staat
                        ref = self.imu_reader.reference()
                        self.leveler.set_reference(ref)
                        if ref is None:
                            self.get_logger().warn('waterpas: geen verse IMU-metingen, deze loop zonder correctie')
                        else:
                            self.get_logger().info(f'waterpas referentie roll {ref[0]:+.2f} pitch {ref[1]:+.2f}')
            elif self.state == 'moving' and self.zero_since is None:
                # Zie STOP_DEBOUNCE_S -- niet meteen stoppen, eerst afwachten
                # of dit een kortstondige dip is (normaal Nav2-controllergedrag)
                # of een echte stop.
                self.zero_since = self.get_clock().now()

    def _check_stop_debounce(self):
        with self._lock:
            if self.state != 'moving' or self.zero_since is None:
                return
            elapsed = (self.get_clock().now() - self.zero_since).nanoseconds / 1e9
            should_stop = elapsed > STOP_DEBOUNCE_S
        if should_stop:
            self._do_stable_stop()

    def _step(self):
        if self.state != 'moving':
            return
        with self._lock:
            travel_x, travel_y, rotate, target_speed = self.travel_x, self.travel_y, self.rotate, self.target_speed
        # TEST 11 aug 2026 (sway uit tijdens pure rotatie) WEERLEGD -- ratio
        # bleef ~2.4x, vrijwel gelijk aan met sway aan. Teruggezet naar altijd
        # aan. Zie PROBLEMS.md voor de volledige rf2o-overschatting-bevinding.
        ct = self._contact_snapshot()
        positions, _ = self.engine.foot_targets(
            self.global_phase, self.gait,
            travel_x=travel_x, travel_z=travel_y, rotate=rotate,
            target_speed=target_speed, body_sway=True, body_dip=True, contacts=ct)
        self.iface.send(self._level(positions))
        self._log_comp(ct)
        self.global_phase = (self.global_phase + DT / self.gait.cycle_time_s) % 1.0

    def _contact_snapshot(self):
        return self.contacts.snapshot() if self.contacts is not None else None

    def _log_comp(self, ct):
        if self._clog is None or self.engine.comp is None:
            return
        row = [f'{time.time():.3f}']
        for leg in CONTACT_LEGS:          # zelfde volgorde als de kolomkoppen
            st = self.engine.comp.state[leg]
            row += [int(st['planted']), f"{st['hold']:.1f}", '' if ct is None or leg not in ct else int(ct[leg])]
        for leg in CONTACT_LEGS:          # 29 nov 2026: zwaaifase, afgekeurd-vlag en opgedragen hoogte, voor analyse achteraf
            st = self.engine.comp.state[leg]
            row += ['' if st['swing_t'] is None else f"{st['swing_t']:.3f}", int(st['early']), f"{st['cur']:.1f}"]
        row += [f"{self.engine.comp.state[leg]['depth']:.1f}" for leg in CONTACT_LEGS]    # hoeveel gezakt bij het zoeken
        self._clog.write(','.join(map(str, row)) + '\n')
        self._clog.flush()

    def _publish_stm32_yaw(self):
        try:
            attitude = self.mutod.read_attitude()
        except (ConnectionError, RuntimeError) as exc:
            self.get_logger().warn(f'read_attitude mislukt: {exc}', throttle_duration_sec=5.0)
            return
        if self._alog is not None:
            self._alog.write(f'{time.time():.3f},{attitude["roll_deg"]},{attitude["pitch_deg"]},{attitude["yaw_deg"]}\n')
            self._alog.flush()
        yaw_rad = math.radians(attitude["yaw_deg"])
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        msg.orientation.z = math.sin(yaw_rad / 2.0)
        msg.orientation.w = math.cos(yaw_rad / 2.0)
        # Alleen yaw vertrouwd (roll/pitch niet uitgelezen door dit commando);
        # covariantie klein voor yaw, groot voor de rest zodat EKF alleen yaw fuseert.
        msg.orientation_covariance[0] = 99999.0
        msg.orientation_covariance[4] = 99999.0
        msg.orientation_covariance[8] = 0.02
        msg.angular_velocity_covariance[0] = -1.0
        msg.linear_acceleration_covariance[0] = -1.0
        self.imu_pub.publish(msg)

    def _do_stable_stop(self):
        """Vloeiende stop: decel binnen de gait (target_speed -> 0) gevolgd
        door sinusoidale interpolatie naar NEUTRAL_POS. Zelfde patroon als
        stable_stop() in phoenix_yaw_drift_test.py, gegeneraliseerd naar
        gecombineerde travel_x+rotate (de referentie-implementatie test alleen
        pure vooruit/achteruit, geen gecombineerde beweging+draai)."""
        self.get_logger().info('Vloeiende stop-sequentie (decel + neutraal)')
        with self._lock:
            last_travel_x, last_travel_y, last_rotate = self.travel_x, self.travel_y, self.rotate

        # TEST 11 aug 2026 (sway tijdens decel uitfaseren) GEEN AANTOONBAAR
        # EFFECT op de naslinger -- teruggezet naar de oorspronkelijke,
        # normale sway/dip tijdens decel. Zie PROBLEMS.md voor de
        # settle_curve_test.py-resultaten van beide varianten.
        decel_steps = int(DECEL_DURATION_S * HZ)
        last_pos = None
        for _ in range(decel_steps):
            ct = self._contact_snapshot()     # compensatie blijft aan tijdens de stop (geen sprong naar de normale hoogte)
            positions, _ = self.engine.foot_targets(
                self.global_phase, self.gait,
                travel_x=last_travel_x, travel_z=last_travel_y, rotate=last_rotate,
                target_speed=0.0, body_sway=True, body_dip=True, contacts=ct)
            positions = self._level(positions)     # waterpas blijft aan tijdens het uitlopen (geen sprong)
            self.iface.send(positions)
            last_pos = positions
            time.sleep(DT)
            self.global_phase = (self.global_phase + DT / self.gait.cycle_time_s) % 1.0

        neutral_steps = int(NEUTRAL_DURATION_S * HZ)
        for s in range(1, neutral_steps + 1):
            t = ease(s / neutral_steps)
            interp = [(fx + (nx - fx) * t, fy + (ny - fy) * t, fz + (nz - fz) * t)
                      for (fx, fy, fz), (nx, ny, nz) in zip(last_pos, NEUTRAL_POS)]
            self.iface.send(interp)
            time.sleep(DT)

        with self._lock:
            self.travel_x = 0.0
            self.travel_y = 0.0
            self.rotate = 0.0
            self.target_speed = 0.0
            self.state = 'idle'
            self.zero_since = None
            self.settling_until = self.get_clock().now() + Duration(seconds=SETTLING_DURATION_S)

    def _publish_settling(self):
        settling = False
        with self._lock:
            if self.settling_until is not None:
                if self.get_clock().now() < self.settling_until:
                    settling = True
                else:
                    self.settling_until = None
        self.settling_pub.publish(Bool(data=settling))

    def timeout_check(self):
        elapsed = (self.get_clock().now() - self.last_cmd).nanoseconds / 1e9
        if elapsed > CMD_TIMEOUT_S and self.state == 'moving':
            self.get_logger().info(f'Timeout ({CMD_TIMEOUT_S}s zonder nieuw cmd_vel)')
            self._do_stable_stop()
            return
        self._check_stop_debounce()

    def destroy_node(self):
        if self.state == 'moving':
            self._do_stable_stop()
        if self.imu_reader is not None:
            self.imu_reader.stop()
        self.iface.destroy()
        super().destroy_node()


def main():
    _require_mutod()
    rclpy.init()
    node = PhoenixDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
