#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
body_pose.py - Laag 2 body pose control voor Yahboom Muto RS
Organische variant: overshoot-easing, doorlopende splines, ademhaling,
soft start/stop (aanzwellen en wegebben i.p.v. harde randen).

  python3 body_pose.py breathe
  python3 body_pose.py sweep
  python3 body_pose.py circle
  python3 body_pose.py periscope
  python3 body_pose.py demo
"""

import sys, time, math, serial
sys.path.insert(0, "/home/pi/muto/MutoLib/MutoLib")

from MutoLib.leg import RealLeg
from MutoLib.servo import Servo
from MutoLib.base import point3d
from MutoLib.config import k_standby, angleLimitation

# ---------------------------------------------------------------- constanten
SERIAL_PORT = "/dev/myserial"
BAUD        = 115200
RATE_HZ     = 40.0          # hoger = soepeler (zak naar 30 als serieel stottert)
DT          = 1.0 / RATE_HZ

LIM_TX = 30.0; LIM_TY = 30.0; LIM_TZ = 30.0
LIM_ROLL  = math.radians(10.0)
LIM_PITCH = math.radians(10.0)
LIM_YAW   = math.radians(20.0)  # was 14.0; IK-grens gemeten op 25.6 graden, 5 graden marge aangehouden

def set_exec_time(ser, ms):
    """Zet STM32-servo-executietijd (register 0x2C), zelfde protocol als
    phoenix_gait.py. Laat de servo zelf interpoleren tussen commando's,
    voorkomt harde sprongen bij grotere frame-to-frame deltas."""
    if ms <= 0:
        return
    hi = (ms >> 8) & 0xFF
    lo = ms & 0xFF
    length = 0x0A
    wr = 0x01
    addr = 0x2C
    checksum = (0xFF - (length + wr + addr + hi + lo)) & 0xFF
    packet = bytes([0x55, 0x00, length, wr, addr, hi, lo, checksum, 0x00, 0xAA])
    ser.write(packet)


# ---------------------------------------------------------------- easing
def ease_out_back(t, s=1.15):
    """Elastisch 'inveren': schiet licht voorbij en zakt terug naar exact 1."""
    if t <= 0: return 0.0
    if t >= 1: return 1.0
    t -= 1.0
    return t * t * ((s + 1) * t + s) + 1.0

def smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)

def envelope(t, total, ramp=1.2):
    """Amplitude-multiplier 0->1->0: zwelt aan over 'ramp' sec, ebt weg over
       'ramp' sec, vol ertussenin. Geeft zachte start/stop binnen een truc."""
    if total <= 2 * ramp:                     # te kort: symmetrische bult
        return smoothstep(min(t, total - t) / max(ramp, 1e-3))
    if t < ramp:          return smoothstep(t / ramp)
    if t > total - ramp:  return smoothstep((total - t) / ramp)
    return 1.0

def _catmull(p0, p1, p2, p3, t):
    """Catmull-Rom (C1-continu -> vloeiend door waypoints)."""
    t2 = t * t; t3 = t2 * t
    return 0.5 * ((2*p1) + (-p0 + p2)*t
                  + (2*p0 - 5*p1 + 4*p2 - p3)*t2
                  + (-p0 + 3*p1 - 3*p2 + p3)*t3)

# ---------------------------------------------------------------- pose engine
class BodyPose:
    def __init__(self, ser):
        self.ser = ser
        self.servo = Servo(ser)
        self.legs  = [RealLeg(i, self.servo) for i in range(6)]
        self.neutral = [point3d(p[0], p[1], p[2]) for p in k_standby]
        self.current = (0.0,)*6
        self.idle = True                 # subtiele ademhaling onder alles
        self.idle_gain = 1.0             # 0..1, voor soft fade in/out
        self._t0 = time.time()

    # -- kinematica ----------------------------------------------------
    @staticmethod
    def _rot(roll, pitch, yaw):
        cr, sr = math.cos(roll),  math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw),   math.sin(yaw)
        return ((cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr),
                (sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr),
                (-sp,   cp*sr,            cp*cr))

    def _targets(self, tx, ty, tz, roll, pitch, yaw):
        R = self._rot(roll, pitch, yaw)
        out = []
        for p in self.neutral:
            dx, dy, dz = p.x - tx, p.y - ty, p.z - tz
            out.append(point3d(R[0][0]*dx + R[1][0]*dy + R[2][0]*dz,
                               R[0][1]*dx + R[1][1]*dy + R[2][1]*dz,
                               R[0][2]*dx + R[1][2]*dy + R[2][2]*dz))
        return out

    def _validate(self, targets):
        for leg, t in zip(self.legs, targets):
            local = leg.translate2local(t)
            try:
                a = leg.inverse_kinematics(local)
            except (ValueError, ZeroDivisionError):
                return False
            for ang, (lo, hi) in zip((a[0], -a[1], a[2]), angleLimitation):
                if not (lo - 1e-6 <= ang <= hi + 1e-6):
                    return False
        return True

    def _idle_offset(self):
        if not self.idle:
            return (0.0, 0.0)
        t = time.time() - self._t0
        g = self.idle_gain
        tz   = g * 3.0 * math.sin(2*math.pi*t/4.2)
        roll = g * math.radians(0.4) * math.sin(2*math.pi*t/6.7)
        return (tz, roll)

    # -- publieke API --------------------------------------------------
    def set_pose(self, tx=0, ty=0, tz=0, roll=0, pitch=0, yaw=0):
        itz, iroll = self._idle_offset()
        tz += itz; roll += iroll
        tx = max(-LIM_TX, min(LIM_TX, tx)); ty = max(-LIM_TY, min(LIM_TY, ty))
        tz = max(-LIM_TZ, min(LIM_TZ, tz))
        roll  = max(-LIM_ROLL,  min(LIM_ROLL,  roll))
        pitch = max(-LIM_PITCH, min(LIM_PITCH, pitch))
        yaw   = max(-LIM_YAW,   min(LIM_YAW,   yaw))
        targets = self._targets(tx, ty, tz, roll, pitch, yaw)
        if not self._validate(targets):
            # Graceful degradation: binaire zoektocht naar de grootste
            # veilige stap tussen self.current (altijd geldig — laatst
            # succesvolle pose) en goal. self.current schuift mee bij elke
            # (ook gedeeltelijke) stap, zodat de afstand tot het doel nooit
            # onbeheerst kan oplopen als opeenvolgende frames falen.
            goal = (tx, ty, tz, roll, pitch, yaw)
            lo, hi = 0.0, 1.0   # lo = altijd geldig (current), hi = doel
            best = self.current
            for _ in range(8):
                mid = (lo + hi) / 2
                cand = tuple(c + (g - c) * mid
                             for c, g in zip(self.current, goal))
                cand_targets = self._targets(*cand)
                if self._validate(cand_targets):
                    best = cand
                    lo = mid
                else:
                    hi = mid
            if best != self.current:
                if getattr(self, "_diag", False):
                    t = time.time() - self._t0
                    print(f"[IK-SHRINK] t={t:.2f}s reikwijdte={lo:.3f} "
                          f"doel: tx={tx:.1f} ty={ty:.1f} tz={tz:.1f} "
                          f"roll={math.degrees(roll):.1f} pitch={math.degrees(pitch):.1f} "
                          f"yaw={math.degrees(yaw):.1f}")
                best_targets = self._targets(*best)
                for leg, tp in zip(self.legs, best_targets):
                    leg.move_tip(tp)
                self.current = best
                return True
            if getattr(self, "_diag", False):
                t = time.time() - self._t0
                print(f"[IK-HOLD] t={t:.2f}s doel: tx={tx:.1f} ty={ty:.1f} tz={tz:.1f} "
                      f"roll={math.degrees(roll):.1f} pitch={math.degrees(pitch):.1f} "
                      f"yaw={math.degrees(yaw):.1f}")
            return False
        for leg, t in zip(self.legs, targets):
            leg.move_tip(t)
        self.current = (tx, ty, tz, roll, pitch, yaw)
        return True

    def goto_pose(self, tx=0, ty=0, tz=0, roll=0, pitch=0, yaw=0,
                  duration=1.0, ease=ease_out_back):
        start = self.current
        goal  = (tx, ty, tz, roll, pitch, yaw)
        steps = max(2, int(duration * RATE_HZ))
        for s in range(1, steps + 1):
            f = ease(s / steps)
            self.set_pose(*[a + (b - a) * f for a, b in zip(start, goal)])
            time.sleep(DT)

    def flow_through(self, waypoints, seg_time=1.1, loops=1, closed=True):
        wp = list(waypoints); n = len(wp)
        steps = max(2, int(seg_time * RATE_HZ))
        order = list(range(n)) * loops
        if closed:
            order += [0]
        for k in range(len(order) - 1):
            i0 = order[k]
            p1 = wp[i0]; p2 = wp[order[k+1]]
            p0 = wp[order[k-1]] if k > 0 else wp[i0]
            p3 = wp[order[k+2]] if k+2 < len(order) else p2
            for s in range(steps):
                t = s / steps
                pose = [_catmull(p0[j], p1[j], p2[j], p3[j], t) for j in range(6)]
                self.set_pose(*pose)
                time.sleep(DT)

    def neutral_stand(self, duration=1.4):
        self.goto_pose(0,0,0,0,0,0, duration)

    # -- soft start / stop --------------------------------------------
    def soft_start(self, ramp=1.8):
        """Zacht van huidige stand naar neutraal; ademhaling fadet in."""
        self.idle = True
        steps = max(2, int(ramp * RATE_HZ))
        for s in range(1, steps + 1):
            self.idle_gain = smoothstep(s / steps)   # ademhaling zwelt aan
            self.set_pose(0, 0, 0, 0, 0, 0)
            time.sleep(DT)
        self.idle_gain = 1.0

    def soft_stop(self, ramp=1.6):
        """Ademhaling ebt weg, komt tot volledige rust in neutraal."""
        steps = max(2, int(ramp * RATE_HZ))
        for s in range(1, steps + 1):
            self.idle_gain = 1.0 - smoothstep(s / steps)
            self.set_pose(0, 0, 0, 0, 0, 0)
            time.sleep(DT)
        self.idle = False
        self.idle_gain = 1.0
        self.set_pose(0, 0, 0, 0, 0, 0)      # exact neutraal, geen idle

# ---------------------------------------------------------------- trucs
def trick_breathe(bp, cycles=4, period=3.2, amp=13.0):
    print("[breathe]")
    total = cycles * period
    t0 = time.time()
    while (t := time.time() - t0) < total:
        e = envelope(t, total, ramp=period*0.6)
        tz   = e * amp * math.sin(2*math.pi*t/period)
        roll = e * math.radians(1.5) * math.sin(2*math.pi*t/period + math.pi/2)
        bp.set_pose(tz=tz, roll=roll)
        time.sleep(DT)

def trick_sweep(bp):
    print("[sweep]")
    # Vereenvoudigd tot puur links-rechts kijken (yaw) — de roll/pitch/tz
    # waypoints veroorzaakten IK-HOLD (combinatie van assen buiten bereik,
    # zie GAIT.md sessie 10 aug). Yaw alleen faalde nooit.
    y = math.radians(18)  # was 12; ruimte binnen nieuwe LIM_YAW=20 benut
    wp = [(0,0,0,  0,  0,  0),
          (0,0,0,  0,  0,  y),
          (0,0,0,  0,  0,  0),
          (0,0,0,  0,  0, -y)]
    bp.flow_through(wp, seg_time=1.15, loops=2, closed=True)

def trick_circle(bp, cycles=3, period=4.2, radius=14.0):
    print("[circle]")
    total = cycles * period
    t0 = time.time()
    while (t := time.time() - t0) < total:
        e = envelope(t, total, ramp=period*0.7)
        ph = 2*math.pi*t/period
        tx = e * radius*math.cos(ph); ty = e * radius*math.sin(ph)
        roll  = e * math.radians(2.0) * -math.sin(ph)
        pitch = e * math.radians(2.0) *  math.cos(ph)
        bp.set_pose(tx=tx, ty=ty, roll=roll, pitch=pitch)
        time.sleep(DT)

def trick_periscope(bp):
    print("[periscope]")
    bp.goto_pose(tz=+25, duration=1.8); time.sleep(0.4)
    bp.goto_pose(tz=-25, duration=2.2); time.sleep(0.4)
    bp.neutral_stand(1.5)

TRICKS = {"breathe": trick_breathe, "sweep": trick_sweep,
          "circle": trick_circle, "periscope": trick_periscope}

# ---------------------------------------------------------------- main
def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "demo"
    ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.5)
    time.sleep(0.3)
    set_exec_time(ser, 20)   # hardware-interpolatie: 20ms < 25ms frametijd (40Hz)
    bp = BodyPose(ser)

    print("Soft start...")
    bp.soft_start(ramp=1.8)

    try:
        if name == "demo":
            for fn in TRICKS.values():
                fn(bp); time.sleep(0.4)
            bp.soft_stop(ramp=1.6)
        elif name in TRICKS:
            TRICKS[name](bp)
            bp.soft_stop(ramp=1.6)
        else:
            print(f"Onbekend '{name}'. Keuze: {', '.join(TRICKS)} of demo")
            return
    except KeyboardInterrupt:
        print("\nOnderbroken - soft stop.")
        bp.soft_stop(ramp=1.4)
    finally:
        set_exec_time(ser, 0)   # interpolatie uit bij afsluiten
        time.sleep(0.1)
        ser.close(); print("Klaar.")

if __name__ == "__main__":
    main()
