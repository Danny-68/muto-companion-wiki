#!/usr/bin/env python3
"""emotions.py -- 6 okt 2026, stap B ("pauzes expressief maken").

Gebaren als lichaamshouding-banen RELATIEF aan de echte stand van de robot, bovenop
body_pose.py's BodyPose-engine (6-DOF houding + IK). Dit bestand is bewust ALLEEN
OFFLINE: het stuurt niets naar de robot. `python3 emotions.py validate` rekent elk
gebaar frame voor frame (40 Hz, zoals de engine zelf) na op:
  - IK geldig voor alle 6 poten (geen IK-SHRINK/IK-HOLD in de engine),
  - marge tot de gewrichtslimieten (angleLimitation),
  - maximale gewrichtssnelheid, vergeleken met de bestaande tricks uit body_pose.py
    (die draaiden al live: ademhaling, sweep, cirkel) -- een nieuw gebaar mag niet
    harder bewegen dan wat al bewezen veilig was,
  - begint en eindigt exact op de stand (nul offset, nul snelheid door de envelope).

Waarom RELATIEF aan de echte stand: BodyPose's eigen neutraal (femur -30, tibia -15)
is NIET de stand waarin de robot staat (gemeten 6 okt 2026: femur ~-35, tibia ~-20);
de echte stand komt overeen met dat neutraal ~6.7 mm LAGER (tz). Zonder die
correctie springt het eerste frame ~5 graden per gewricht.

Speelmodule (via mutod's MutodSerialShim) en de stop-teller in mutod komen pas
NADAT deze validatie slaagt -- zie muto_expressive_gestures_inventory-memory.
"""
import math
import sys
from dataclasses import dataclass
from typing import Callable

sys.path.insert(0, "/home/pi")
import body_pose as bp  # noqa: E402  (BodyPose, envelope, _catmull, limieten; importeren opent GEEN poort)

BASELINE_TZ_MM = -6.7          # echte stand t.o.v. BodyPose-neutraal (gemeten, restfout 1.7 graden totaal)
RATE_HZ = bp.RATE_HZ           # 40 -- de snelheid waarop de BESTAANDE tricks in body_pose.py draaiden (referentie)
DT = 1.0 / RATE_HZ
# 6 okt 2026: elke pose = 18 motor-frames (3 per poot, adres 0x40) van 12 B = 216 B -> ~19 ms lijntijd + 18 x 1 ms
# inter-frame-slaap in mutod's write_raw_frames = ~19-37 ms per pose. Het 40 Hz-budget (25 ms) is dus te krap;
# gebaren zijn langzaam (<= ~35 gr/s) en kunnen op 20 Hz (50 ms) met <= 1.75 gr per frame. Gevalideerd op DEZE snelheid.
PLAY_RATE_HZ = 20
FIRST_TEST_SCALE = 0.5        # amplitudeschaal van de eerste fysieke test (alle offsets x 0.5)
MIN_MARGIN_DEG = 2.0           # minstens zoveel graad tot een gewrichtslimiet, op elk frame
RAMP_S = 0.8                   # zacht aan- en afzwellen (envelope)
_rad = math.radians


@dataclass
class Gesture:
    name: str
    description: str
    duration_s: float
    # t (s) -> (tx, ty, dz, roll, pitch, yaw) bij schaal 1.0 -- mm en radialen, AL MET envelope
    offsets: Callable[[float], tuple]
    # Eigen snelheidsgrens (gr/s) voor DIT gebaar i.p.v. de globale bewezen grens. Bewust een uitzondering per gebaar, nooit
    # globaal: alleen na expliciete gebruikerswens, en altijd stapsgewijs te testen via de schaalknop.
    speed_cap: float = None


def _env(t: float, total: float, ramp: float = RAMP_S) -> float:
    return bp.envelope(t, total, ramp)


# AS-NAMEN (gemeten 6 okt 2026, bevestigd door de eerste fysieke "yes"-test): in BodyPose loopt x LINKS-RECHTS en y
# VOOR-ACHTER (neutrale voeten: RF/RM/RR op x>0, LF/LM/LR op x<0; voor y>0, achter y<0). Daarom:
#   BodyPose-"roll"  (index 3) = kanteling om de x-as = VOOR-ACHTER knikken (voorpoten -17.7 mm, achterpoten +18.4 mm bij 5 gr)
#   BodyPose-"pitch" (index 4) = kanteling om de y-as = LINKS-RECHTS schommelen (rechts +14..+20 mm, links -13..-20 mm)
# De offsets-tuple is (tx, ty, dz, roll, pitch, yaw) in BodyPose-termen. Hieronder heten ze NOD (= roll-slot) en SWAY (= pitch-slot).
# Mijn eerste "yes" gebruikte het pitch-slot en schommelde dus links-rechts ("ik twijfel") i.p.v. te knikken.

# Ontwerpregels uit de offline verkenning van 6 okt 2026 (NB: de tabellen "pitch"/"roll" daar zijn BodyPose-namen, dus
# pitch = SWAY, roll = NOD) (kleinste marge tot een gewrichtslimiet):
#  - YAW is overal veilig (marge >= 6 graden tot +-16 graden, op elke hoogte).
#  - PITCH/ROLL zijn op de echte (lage) stand bijna onmogelijk (pitch +-4: ongeldig bij dz=0); ze werken pas als het
#    lichaam OMHOOG gaat: pitch +-5 vraagt dz >= +9 mm (marge 2.8), roll +-4 vraagt dz >= +6 mm (marge 3.9).
#  - Zakken kan maar ~8 mm (marge 3.2), en dan GEEN pitch/roll erbij.
#  - Snelheid: gewrichtssnelheid ~ amplitude x frequentie; de bewezen bovengrens is 38.9 gr/s (sweep).


def _curious(t: float) -> tuple:
    T = 4.2
    e = _env(t, T, 0.8)
    return (0.0, 0.0, e * 3.0, 0.0, 0.0, e * _rad(12) * math.sin(2 * math.pi * t / T))


def _yes(t: float) -> tuple:
    T = 4.8
    e = _env(t, T, 0.8)
    nod = e * _rad(4) * math.sin(2 * math.pi * t / 2.4)      # voor-achter knikken = BodyPose-ROLL-slot
    return (0.0, 0.0, e * 9.0, nod, 0.0, 0.0)


def _no(t: float) -> tuple:
    T = 4.8
    e = _env(t, T, 0.6)
    return (0.0, 0.0, e * 3.0, 0.0, 0.0, e * _rad(8) * math.sin(2 * math.pi * t / 2.4))


def _excited(t: float) -> tuple:
    # 6 okt 2026 (gebruikerswens na de eerste fysieke test): "snel op en neer, zoals mensen doen, zonder te springen".
    # Alleen verticaal veren (dz); de voeten blijven op de grond (de IK houdt ze vast, het LICHAAM veert). 2.5 Hz is het
    # tempo waarop mensen veren; +-3 mm past net binnen de snelheidsgrens (femur 0.80 gr/mm -> 2*pi*2.5*3*0.80 = 37.7 gr/s).
    # Gebruiker wilde 'iets meer amplitude': binnen DEZELFDE snelheidsgrens kan dat alleen met een lager tempo -> nu 2.0 Hz met
    # +-3.8 mm (2*pi*2.0*3.8*0.80 = 38.2 gr/s), piek-tot-piek 7.6 mm i.p.v. 6 (+27%). Meer vraagt een hogere snelheidsgrens.
    # 6 okt 2026 (gebruiker: 'deze amplitude maal twee'): nu +-7.6 mm @ 2.0 Hz = 2*pi*2.0*7.6*0.80 = 76 gr/s, dus een EIGEN
    # snelheidsgrens (speed_cap=80) voor dit gebaar. Stapsgewijs testen: schaal 0.5 = de vorige versie (+-3.8 mm, 36 gr/s, live
    # bevestigd), 0.75 = x1.5 (+-5.7 mm, ~54 gr/s), 1.0 = x2 (+-7.6 mm, ~73 gr/s; het snelste ooit live).
    T = 3.0
    e = _env(t, T, 0.5)
    return (0.0, 0.0, e * (7.6 + 7.6 * math.sin(2 * math.pi * 2.0 * t)), 0.0, 0.0, 0.0)


def _sad(t: float) -> tuple:
    T = 5.0
    e = _env(t, T, 1.5)
    return (0.0, 0.0, -e * 6.0, 0.0, 0.0, -e * _rad(8))


GESTURES = {g.name: g for g in (
    Gesture("curious", "iets omhoog (+3 mm), eenmaal links-rechts kijken (yaw +-12 graden, 4.2 s)", 4.2, _curious),
    Gesture("yes", "rechtop (+9 mm) met een ja-knik (VOOR-ACHTER kantelen +-4 graden, 2 keer, 4.8 s)", 4.8, _yes),
    Gesture("no", "iets omhoog (+3 mm), nee-schudden (yaw +-8 graden, 2 keer, 4.8 s)", 4.8, _no),
    Gesture("excited", "snel op-en-neer veren (+-7.6 mm, 2.0 Hz) rond +7.6 mm, voeten blijven op de grond (3 s); schaal 0.5 = +-3.8 mm", 3.0, _excited, speed_cap=80.0),
    Gesture("sad", "langzaam zakken (-6 mm) en wegkijken (yaw -8 graden), vasthouden, terug (5 s)", 5.0, _sad),
)}


def gesture_frames(g: Gesture, scale: float, rate: float = None):
    """Absolute poses (tx,ty,tz,roll,pitch,yaw) per frame, geklemd op BodyPose's limieten.
    Geeft (frames, aantal_geklemd)."""
    rate = rate or PLAY_RATE_HZ
    frames, clamped = [], 0
    n = int(round(g.duration_s * rate)) + 1
    for i in range(n):
        tx, ty, dz, roll, pitch, yaw = (v * scale for v in g.offsets(i / rate))
        pose = (tx, ty, BASELINE_TZ_MM + dz, roll, pitch, yaw)
        c = (max(-bp.LIM_TX, min(bp.LIM_TX, pose[0])), max(-bp.LIM_TY, min(bp.LIM_TY, pose[1])),
             max(-bp.LIM_TZ, min(bp.LIM_TZ, pose[2])), max(-bp.LIM_ROLL, min(bp.LIM_ROLL, pose[3])),
             max(-bp.LIM_PITCH, min(bp.LIM_PITCH, pose[4])), max(-bp.LIM_YAW, min(bp.LIM_YAW, pose[5])))
        if c != pose:
            clamped += 1
        frames.append(c)
    return frames, clamped


class _FakeSerial:
    """Nep-seriele poort: elke write is een BUG in een offline validatie."""
    is_open = True

    def write(self, _b):
        raise SystemExit("emotions.py validate: onverwachte hardware-write!")

    def flush(self):
        pass

    def read(self, _n=1):
        return b""

    def reset_input_buffer(self):
        pass


def analyse(frames, rate: float = None):
    """Per frame: IK-geldigheid, marge tot limieten, gewrichtssnelheid. -> dict."""
    rate = rate or RATE_HZ
    body = bp.BodyPose(_FakeSerial())
    names = ("RF", "RM", "RR", "LR", "LM", "LF")
    joints = ("coxa", "femur", "tibia")
    invalid, min_margin, where, max_speed, speed_where = 0, 1e9, None, 0.0, None
    prev = None
    for fi, pose in enumerate(frames):
        targets = body._targets(*pose)
        if not body._validate(targets):
            invalid += 1
        cur = []
        for li, (leg, tp) in enumerate(zip(body.legs, targets)):
            try:
                a = leg.inverse_kinematics(leg.translate2local(tp))
            except (ValueError, ZeroDivisionError):
                cur.append(None)
                continue
            ang = (a[0], -a[1], a[2])
            cur.append(ang)
            for ji, (v, (lo, hi)) in enumerate(zip(ang, bp.angleLimitation)):
                m = min(v - lo, hi - v)
                if m < min_margin:
                    min_margin, where = m, (fi, names[li], joints[ji], v)
        if prev is not None:
            for li, (p, c) in enumerate(zip(prev, cur)):
                if p is None or c is None:
                    continue
                for ji in range(3):
                    sp = abs(c[ji] - p[ji]) * rate
                    if sp > max_speed:
                        max_speed, speed_where = sp, (fi, names[li], joints[ji])
        prev = cur
    return {"frames": len(frames), "invalid": invalid, "min_margin": min_margin, "margin_at": where,
            "max_speed": max_speed, "speed_at": speed_where}


def reference_tricks():
    """Frames van de BESTAANDE tricks (al live gedraaid): ademhaling, cirkel, sweep -- absolute poses t.o.v.
    BodyPose-neutraal zoals body_pose.py ze zelf stuurt."""
    out = {}
    fr, total, period = [], 4 * 3.2, 3.2
    for i in range(int(total * RATE_HZ) + 1):
        t = i * DT
        e = bp.envelope(t, total, ramp=period * 0.6)
        fr.append((0, 0, e * 13.0 * math.sin(2 * math.pi * t / period), e * _rad(1.5) * math.sin(2 * math.pi * t / period + math.pi / 2), 0, 0))
    out["breathe (bestaand)"] = fr
    fr, total, period = [], 3 * 4.2, 4.2
    for i in range(int(total * RATE_HZ) + 1):
        t = i * DT
        e = bp.envelope(t, total, ramp=period * 0.7)
        ph = 2 * math.pi * t / period
        fr.append((e * 14.0 * math.cos(ph), e * 14.0 * math.sin(ph), 0, e * _rad(2) * -math.sin(ph), e * _rad(2) * math.cos(ph), 0))
    out["circle (bestaand)"] = fr
    y = _rad(18)
    wp = [(0, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, y), (0, 0, 0, 0, 0, 0), (0, 0, 0, 0, 0, -y)]
    order = list(range(4)) * 2 + [0]
    fr, steps = [], int(1.15 * RATE_HZ)
    for k in range(len(order) - 1):
        p1, p2 = wp[order[k]], wp[order[k + 1]]
        p0 = wp[order[k - 1]] if k > 0 else p1
        p3 = wp[order[k + 2]] if k + 2 < len(order) else p2
        for s in range(steps):
            fr.append(tuple(bp._catmull(p0[j], p1[j], p2[j], p3[j], s / steps) for j in range(6)))
    out["sweep (bestaand)"] = fr
    return out


def validate(scales=(0.5, 1.0)) -> int:
    print("== REFERENTIE: bestaande tricks uit body_pose.py (draaiden al live)")
    ref_speed, ref_margin = 0.0, 1e9
    for name, fr in reference_tricks().items():
        r = analyse(fr)
        ref_speed, ref_margin = max(ref_speed, r["max_speed"]), min(ref_margin, r["min_margin"])
        print(f"  {name:20s} frames={r['frames']:4d} ongeldig={r['invalid']} min.marge={r['min_margin']:5.1f}gr max.snelheid={r['max_speed']:6.1f} gr/s")
    print(f"  -> toegestane bovengrens snelheid voor nieuwe gebaren: {ref_speed:.1f} gr/s (niet harder dan wat al bewezen was)\n")
    print(f"== NIEUWE GEBAREN (gevalideerd op de afspeelsnelheid {PLAY_RATE_HZ} Hz)")
    fails = 0
    print(f"{'gebaar':9s} {'schaal':>6s} {'frames':>6s} {'ongeldig':>8s} {'geklemd':>7s} {'min.marge':>9s} {'max.snelh.':>10s}  start/eind   oordeel")
    for g in GESTURES.values():
        for s in scales:
            fr, clamped = gesture_frames(g, s)
            r = analyse(fr, PLAY_RATE_HZ)
            base = (0, 0, BASELINE_TZ_MM, 0, 0, 0)
            se = max(max(abs(a - b) for a, b in zip(fr[0], base)), max(abs(a - b) for a, b in zip(fr[-1], base)))
            problems = []
            if r["invalid"]:
                problems.append(f"{r['invalid']} ongeldige frames")
            if clamped:
                problems.append(f"{clamped} frames geklemd")
            if r["min_margin"] < MIN_MARGIN_DEG:
                problems.append(f"marge {r['min_margin']:.1f} < {MIN_MARGIN_DEG}")
            cap = g.speed_cap or ref_speed
            if r["max_speed"] > cap:
                problems.append(f"sneller dan {'de eigen grens' if g.speed_cap else 'bewezen'} ({r['max_speed']:.0f} > {cap:.0f})")
            if se > 1e-9:
                problems.append("start/eind niet op de stand")
            test_scale = s <= FIRST_TEST_SCALE   # alleen de schaal van de eerste fysieke test bepaalt het oordeel; hoger is informatief
            verdict = "PASS" if not problems else ("FAIL: " if test_scale else "(info) ") + "; ".join(problems)
            if problems and test_scale:
                fails += 1
            print(f"{g.name:9s} {s:6.2f} {r['frames']:6d} {r['invalid']:8d} {clamped:7d} {r['min_margin']:8.1f}g {r['max_speed']:8.1f}g/s  {'ok' if se < 1e-9 else 'AFWIJKING'}   {verdict}")
    print("\n== HOOGSTE SLAGENDE SCHAALFACTOR per gebaar (stap 0.05; eerste fysieke test begint op 0.5)")
    for g in GESTURES.values():
        best = 0.0
        for k in range(1, 21):
            sc = k * 0.05
            fr, cl = gesture_frames(g, sc)
            r = analyse(fr, PLAY_RATE_HZ)
            if not r["invalid"] and not cl and r["min_margin"] >= MIN_MARGIN_DEG and r["max_speed"] <= (g.speed_cap or ref_speed):
                best = sc
        print(f"  {g.name:9s} max schaal {best:.2f}   ({g.description})")
    print("\n== GEWRICHTSHOEK-GEBAREN (hand-gepost)")
    for jg in JOINT_GESTURES.values():
        frames, problems = check_joint_gesture(jg.name)
        steps = max((abs(b[sid] - a[sid]) for a, b in zip(frames, frames[1:]) for sid in b), default=0.0) if frames else 0.0
        verdict = "PASS" if not problems else "FAIL: " + "; ".join(problems)
        if problems:
            fails += 1
        print(f"  {jg.name:9s} frames={len(frames):4d} duur={len(frames) / PLAY_RATE_HZ:4.1f}s max.stap={steps:4.2f} gr/frame max.snelheid={steps * PLAY_RATE_HZ:5.1f} gr/s  {verdict}")
    print(f"\nRESULTAAT: {'ALLE GEBAREN GESLAAGD' if not fails else str(fails) + ' combinatie(s) MISLUKT'} (niets naar de robot gestuurd)")
    return 1 if fails else 0


# ---------------------------------------------------------------------------------------------------------
# GEWRICHTSHOEK-GEBAREN (6 okt 2026): hand-gepost door de gebruiker (servo's stroomloos, in de gewenste stand gezet, hoeken
# uitgelezen, zie muto_manual_pose_calibration-memory). Geen IK: BodyPose's limieten (femur >= -45) laten zo'n diepe 'klein
# maken'-stand (femur -90) niet toe, dus de beweging gaat rechtstreeks in gewrichtshoeken van de normale stand naar de
# opgeslagen stand en terug. Tekenconventie = die van robot.state/mutod (coxa, femur, tibia per poot, graden).
# ---------------------------------------------------------------------------------------------------------
import json as _json
import os as _os

POSE_DIR = "/home/pi/muto_poses"
LEG_SERVOS = {"RF": (1, 2, 3), "RM": (4, 5, 6), "RR": (7, 8, 9), "LR": (10, 11, 12), "LM": (13, 14, 15), "LF": (16, 17, 18)}
STANCE_COXA_FEMUR_TIBIA = (0, -36, -20)   # de normale stand zoals wander_executor die commandeert
JOINT_RUNTIME_MS = 100                    # servo-uitvoertijd per frame (2x de frameduur van 50 ms: glad, overlappend)
MOTOR_ANGLE_LIMIT = 90                    # mutod's safety.validate_angle_deg
JOINT_MAX_STEP_DEG = 2.5                  # grootste verandering per servo per frame (rond 20 Hz ~50 gr/s) -- extra veiligheidsmarge


@dataclass
class JointGesture:
    name: str
    description: str
    t_down: float            # stand -> opgeslagen stand
    t_hold: float            # vasthouden
    t_up: float              # opgeslagen stand -> stand
    pose_file: str
    speed_cap: float = None


JOINT_GESTURES = {g.name: g for g in (
    JointGesture("sad_tuck", "zo klein mogelijk maken (hand-gepost door de gebruiker), 4 s zakken, 1.5 s vasthouden, 4 s terug",
                 4.0, 1.5, 4.0, "sad_tuck.json"),
)}


def _smooth(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


def stance_angles() -> dict:
    return {sid: a for ids in LEG_SERVOS.values() for sid, a in zip(ids, STANCE_COXA_FEMUR_TIBIA)}


def load_pose(pose_file: str) -> dict:
    with open(_os.path.join(POSE_DIR, pose_file)) as f:
        return {int(k): int(v) for k, v in _json.load(f)["servos"].items()}


def joint_frames(jg: JointGesture, rate: float = None):
    """Per frame {servo_id: hoek (float)}: stand, dalen, vasthouden, stijgen -- eindigt EXACT op de stand."""
    rate = rate or PLAY_RATE_HZ
    stance, pose = stance_angles(), load_pose(jg.pose_file)
    frames = [dict(stance)]
    nd, nh, nu = (max(1, round(t * rate)) for t in (jg.t_down, jg.t_hold, jg.t_up))
    for k in range(1, nd + 1):
        f = _smooth(k / nd)
        frames.append({sid: stance[sid] + (pose[sid] - stance[sid]) * f for sid in stance})
    for _ in range(nh):
        frames.append(dict(pose))
    for k in range(1, nu + 1):
        f = _smooth(k / nu)
        frames.append({sid: pose[sid] + (stance[sid] - pose[sid]) * f for sid in stance})
    return frames


def check_joint_gesture(name: str):
    """Eisen: alle 18 servo's aanwezig, binnen -90..90 (mutod), per-frame-stap en snelheid binnen de grens,
    begint en eindigt exact op de stand. -> (frames, lijst_problemen)."""
    if name not in JOINT_GESTURES:
        return [], [f"onbekend gewrichtsgebaar {name!r} (keuze: {', '.join(JOINT_GESTURES)})"]
    jg = JOINT_GESTURES[name]
    try:
        frames = joint_frames(jg)
    except (OSError, KeyError, ValueError) as exc:
        return [], [f"pose-bestand onbruikbaar: {exc}"]
    problems = []
    stance = stance_angles()
    if any(set(f) != set(stance) for f in frames):
        problems.append("niet alle 18 servo's in elk frame")
        return frames, problems
    out_of_range = {sid for f in frames for sid, a in f.items() if not -MOTOR_ANGLE_LIMIT <= round(a) <= MOTOR_ANGLE_LIMIT}
    if out_of_range:
        problems.append(f"hoeken buiten +-{MOTOR_ANGLE_LIMIT} voor servo's {sorted(out_of_range)}")
    max_step = max((abs(b[sid] - a[sid]) for a, b in zip(frames, frames[1:]) for sid in stance), default=0.0)
    if max_step > JOINT_MAX_STEP_DEG:
        problems.append(f"stap {max_step:.1f} gr/frame > {JOINT_MAX_STEP_DEG}")
    speed = max_step * PLAY_RATE_HZ
    cap = jg.speed_cap or _reference_speed()
    if speed > cap:
        problems.append(f"sneller dan {'de eigen grens' if jg.speed_cap else 'bewezen'} ({speed:.0f} > {cap:.0f} gr/s)")
    if any(round(frames[0][s]) != stance[s] or round(frames[-1][s]) != stance[s] for s in stance):
        problems.append("start/eind niet exact op de stand")
    return frames, problems


# ---------------------------------------------------------------------------------------------------------
# SPELER (6 okt 2026): stuurt een GEVALIDEERD gebaar via mutod's raw_frames-pad (MutodSerialShim). Alles wat
# hardware of tijd raakt is injecteerbaar, zodat de afbreeklogica zonder robot getest kan worden.
# Bewust NIET gedaan: STM32-register 0x2C (uitvoertijd) wijzigen. body_pose.py's "terug naar 0" is een no-op
# (set_exec_time keert bij ms<=0 meteen terug), dus die waarde zou na een gebaar blijven hangen en de
# oorspronkelijke waarde is niet uit te lezen. De frames zelf dragen al runtime 20 ms.
# ---------------------------------------------------------------------------------------------------------
HOLD_FIRST_S = 0.3        # eerste frame (= stand, max ~2 graden afwijking) eerst laten landen
HOLD_LAST_S = 0.2         # na het laatste frame even laten uitzwenken
POLL_EVERY_FRAMES = 1     # robot.state elk frame (= 20 Hz) pollen voor stop/beweging
MAX_LAG_S = 0.5           # loopt het sturen zoveel achter op de klok, dan is de timing van het gebaar stuk -> afbreken

_ref_cache = {}


def _reference_speed() -> float:
    if "speed" not in _ref_cache:
        _ref_cache["speed"] = max(analyse(fr)["max_speed"] for fr in reference_tricks().values())
    return _ref_cache["speed"]


def check_gesture(name: str, scale: float):
    """Zelfde eisen als `validate`, voor EEN gebaar. -> (frames, lijst_problemen)."""
    if name not in GESTURES:
        return [], [f"onbekend gebaar {name!r} (keuze: {', '.join(GESTURES)})"]
    frames, clamped = gesture_frames(GESTURES[name], scale)
    r = analyse(frames, PLAY_RATE_HZ)
    base = (0, 0, BASELINE_TZ_MM, 0, 0, 0)
    problems = []
    if r["invalid"]:
        problems.append(f"{r['invalid']} ongeldige frames")
    if clamped:
        problems.append(f"{clamped} frames geklemd")
    if r["min_margin"] < MIN_MARGIN_DEG:
        problems.append(f"marge {r['min_margin']:.1f} < {MIN_MARGIN_DEG}")
    cap = GESTURES[name].speed_cap or _reference_speed()
    if r["max_speed"] > cap:
        problems.append(f"sneller dan {'de eigen grens' if GESTURES[name].speed_cap else 'bewezen'} ({r['max_speed']:.0f} > {cap:.0f} gr/s)")
    if max(max(abs(a - b) for a, b in zip(frames[0], base)), max(abs(a - b) for a, b in zip(frames[-1], base))) > 1e-9:
        problems.append("start/eind niet op de stand")
    return frames, problems


class _KeepAliveShim:
    """Omhult MutodSerialShim. BodyPose schrijft GEEN frames als de pose ongewijzigd is (bv. de vasthoudfase van
    'sad'), maar mutod's deadman wordt alleen gevoed door binnenkomende frames: na 0.6 s stilte zet hij stay_put()
    en breekt het gebaar halverwege af. Daarom: is er niets nieuws, stuur dan de LAATSTE batch opnieuw (zelfde
    doelen, dus onschadelijk) -- elk frame bereikt mutod zo."""

    def __init__(self, inner):
        self.inner = inner
        self._cur = []
        self._last = []
        self.resends = 0

    def write(self, data):
        self._cur.append(bytes(data))
        return self.inner.write(data)

    def flush_batch(self):
        if not self._cur and self._last:
            for f in self._last:
                self.inner.write(f)
            self.resends += 1
        elif self._cur:
            self._last = self._cur
        self._cur = []
        self.inner.flush_batch()

    def read(self, size=1):
        return self.inner.read(size)

    def reset_input_buffer(self):
        self.inner.reset_input_buffer()

    @property
    def is_open(self):
        return True


class GesturePlayer:
    def __init__(self, shim, get_state, stop_fn, clock=None, sleep=None):
        """shim: write()/flush_batch() (MutodSerialShim). get_state(): robot.state-resultaat (dict).
        stop_fn(): robot.stop richting mutod. clock/sleep injecteerbaar voor tests."""
        import time as _t
        self.shim, self.get_state, self.stop_fn = _KeepAliveShim(shim), get_state, stop_fn
        self.clock, self.sleep = clock or _t.monotonic, sleep or _t.sleep
        self.last_pose = None

    def _result(self, status, reason, sent, total, t0):
        return {"status": status, "reason": reason, "frames_sent": sent, "frames_total": total,
                "keepalive_resends": self.shim.resends, "elapsed_s": round(self.clock() - t0, 2)}

    def play(self, name: str, scale: float = FIRST_TEST_SCALE) -> dict:
        """BodyPose-gebaar (6-DOF lichaamshouding via IK)."""
        t0 = self.clock()
        frames, problems = check_gesture(name, scale)
        if problems:
            return self._result("refused", "niet gevalideerd: " + "; ".join(problems), 0, len(frames), t0)
        bpose = bp.BodyPose(self.shim)
        bpose.idle = False            # geen ademhaling onder het gebaar
        bpose.current = frames[0]     # IK-terugval (shrink) start bij de stand

        def send(i, pose):
            ok = bpose.set_pose(*pose)
            if not ok or max(abs(a - b) for a, b in zip(bpose.current, pose)) > 1e-9:
                return f"IK wijkt af op frame {i} (engine kromp of weigerde)"
            return None

        return self._run(frames, send, t0)

    def play_joint(self, name: str) -> dict:
        """Gewrichtshoek-gebaar (hand-gepost, bv. sad_tuck): elk frame = 18 MOTOR-frames, geen IK."""
        t0 = self.clock()
        frames, problems = check_joint_gesture(name)
        if problems:
            return self._result("refused", "niet gevalideerd: " + "; ".join(problems), 0, len(frames), t0)
        from mutod import protocol as _proto

        def send(i, frame):
            for sid in sorted(frame):
                hi, lo = _proto.motor_runtime_bytes(JOINT_RUNTIME_MS)
                self.shim.write(_proto.build_write_frame(_proto.MOTOR, [sid, int(frame[sid]) & 0xFF, hi, lo]))
            return None

        return self._run(frames, send, t0)

    def _run(self, frames, send, t0) -> dict:
        """Gedeelde kern: voor-controles, per frame pollen (stop/beweging), sturen, timing bewaken, afbreken."""
        try:
            st0 = self.get_state()
            epoch0 = st0["safety"].get("stop_epoch")
            moving = any(abs(v) > 1e-9 for v in st0["move"]["requested"])
        except (KeyError, TypeError, RuntimeError, ConnectionError, OSError) as exc:
            return self._result("refused", f"robot.state onleesbaar: {exc}", 0, len(frames), t0)
        if epoch0 is None:
            return self._result("refused", "mutod meldt geen stop_epoch (oude mutod? herstart hem)", 0, len(frames), t0)
        if moving:
            return self._result("refused", "robot beweegt (move.requested != 0)", 0, len(frames), t0)

        sent, total = 0, len(frames)
        pose_s = []                   # werkelijke duur van sturen + flush per frame (voor de keuze van de framesnelheid)
        deadline = self.clock()
        stop_needed = True
        status, reason = "completed", "ok"
        try:
            for i, frame in enumerate(frames):
                if i % POLL_EVERY_FRAMES == 0:
                    st = self.get_state()
                    if st["safety"]["stop_epoch"] != epoch0:
                        status, reason, stop_needed = "aborted", "stop-opdracht ontvangen (stop_epoch veranderd)", False
                        break
                    if any(abs(v) > 1e-9 for v in st["move"]["requested"]):
                        status, reason = "aborted", "andere beweging-opdracht tijdens het gebaar"
                        break
                t_pose = self.clock()
                bad = send(i, frame)
                if bad:
                    status, reason = "aborted", bad
                    break
                self.shim.flush_batch()
                pose_s.append(self.clock() - t_pose)
                self.last_pose = frame
                sent += 1
                deadline += 1.0 / PLAY_RATE_HZ + (HOLD_FIRST_S if i == 0 else 0.0)
                lag = self.clock() - deadline
                if lag > MAX_LAG_S:
                    status, reason = "aborted", f"timing loopt {lag:.2f}s achter"
                    break
                self.sleep(max(0.0, deadline - self.clock()))
            if status == "completed":
                self.sleep(HOLD_LAST_S)
        except (RuntimeError, ConnectionError, OSError, KeyError, TypeError) as exc:
            status, reason = "aborted", f"mutod-fout: {exc}"
        if status != "completed" and stop_needed:
            try:
                self.stop_fn()        # laat mutod de benen neerzetten (stay_put); dit hoogt stop_epoch ook op
            except Exception:         # noqa: BLE001 -- best effort, het gebaar is toch al afgebroken
                pass
        res = self._result(status, reason, sent, total, t0)
        if pose_s:
            res["pose_ms_mean"] = round(1000 * sum(pose_s) / len(pose_s), 1)
            res["pose_ms_max"] = round(1000 * max(pose_s), 1)
        return res


def _connect_live():
    """Echte mutod-verbinding. Alleen voor --live."""
    import mutod_client
    client = mutod_client.MutodClient()
    shim = mutod_client.MutodSerialShim(client)

    def get_state():
        resp = client.send_command({"jsonrpc": "2.0", "id": 1, "method": "robot.state", "params": {}})
        return resp["result"]

    return shim, get_state, client.stop


def _dry_run_parts():
    """Zelfde speler, maar elke 'verzending' wordt alleen geteld -- raakt mutod/hardware NIET."""
    import mutod_client

    class _CountingClient:
        frames = 0
        batches = 0

        def send_command(self, cmd):
            if cmd.get("op") == "raw_frames":
                self.batches += 1
                self.frames += len(cmd["frames_hex"])
            return {"ok": True}

    c = _CountingClient()
    return mutod_client.MutodSerialShim(c), (lambda: {"safety": {"stop_epoch": 0}, "move": {"requested": [0.0, 0.0, 0.0]}}), (lambda: None), c


def main(argv):
    if len(argv) > 1 and argv[1] == "validate":
        return validate()
    if len(argv) > 2 and argv[1] == "play":
        name = argv[2]
        scale = float(argv[3]) if len(argv) > 3 and not argv[3].startswith("--") else FIRST_TEST_SCALE
        live = "--live" in argv
        if live:
            shim, get_state, stop_fn = _connect_live()
            print(f"LIVE: speelt {name!r}" + ("" if name in JOINT_GESTURES else f" op schaal {scale}") + " via mutod")
            player = GesturePlayer(shim, get_state, stop_fn)
            res = player.play_joint(name) if name in JOINT_GESTURES else player.play(name, scale)
        else:
            shim, get_state, stop_fn, counter = _dry_run_parts()
            print(f"DROGE RUN (stuurt niets naar mutod): {name!r}" + ("" if name in JOINT_GESTURES else f" op schaal {scale}"))
            player = GesturePlayer(shim, get_state, stop_fn)
            res = player.play_joint(name) if name in JOINT_GESTURES else player.play(name, scale)
            print(f"  frames die verstuurd zouden zijn: {counter.frames} in {counter.batches} batches")
        print(res)
        return 0 if res["status"] == "completed" else 1
    print(__doc__)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
