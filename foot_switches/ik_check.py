"""Offline: gaitcyclus met lift_height X: servohoeken per poot via MutoLib's eigen IK; telt stille IK-fouten ("ik Error")."""
import sys, io, contextlib
sys.path.insert(0, "/root"); sys.path.insert(0, "/home/pi/muto/MutoLib/MutoLib")
from phoenix_gait import PhoenixGait, GAITS, NEUTRAL_POS
from MutoLib import Servo, Leg, point3d

class Cap:
    def write(self, b): return len(b)
    def flush(self): pass
    is_open = True

lift, speed = float(sys.argv[1]), float(sys.argv[2])
srv = Servo(Cap())
rec = {i: [] for i in range(6)}
srv.set_angle_leg = lambda leg, ang: rec[leg - 1].append(tuple(ang))     # vang de berekende hoeken op
legs = [Leg(i, srv) for i in range(6)]
gait = GAITS["tripod"]; gait.lift_height = lift
eng = PhoenixGait()
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    for leg, p in zip(legs, NEUTRAL_POS): legs[NEUTRAL_POS.index(p)].move_tip(point3d(*p))
    for k in range(0, 321):
        pos, _ = eng.foot_targets((k / 100.0) % 1.0, gait, travel_x=speed, travel_z=0.0, rotate=0.0, target_speed=1.0)
        for i, (x, y, z) in enumerate(pos):
            legs[i].move_tip(point3d(x, y, z))
errs = sum(1 for l in buf.getvalue().splitlines() if "ik Error" in l)
print(f"lift {lift:g} mm: stille IK-fouten {errs}")
for i in range(6):
    a = rec[i]
    f = [x[1] for x in a]; t = [x[2] for x in a]; c = [x[0] for x in a]
    print(f"  poot-index {i}: coxa {min(c):4d}..{max(c):4d}  femur {min(f):4d}..{max(f):4d}  tibia {min(t):4d}..{max(t):4d}  ({len(a)} commando's)")
