"""Nep-mutod voor de offline test van servo_calibrate.py: gebruikt de ECHTE regels uit mutod/calibration.py met een
nep-STM32 die de waarde zet ('set'), optelt ('add') of iets anders doet ('weird')."""
from mutod import calibration as cal

BACKUP = {1: 0, 13: -36, 14: -31, 15: -75, **{i: i for i in range(2, 13)}, 16: -23, 17: 68, 18: 11}


class FakeMutod:
    def __init__(self, mode="set", fail_move=False):
        self.values, self.mode, self.fail_move, self.writes = dict(BACKUP), mode, fail_move, []
        self.stance = [0, -36, -19]

    # hal-kant
    def read_servo_offset(self, sid):
        return self.values[sid]

    def write_servo_offset(self, sid, value):
        self.writes.append((sid, value))
        if self.mode == "set":
            self.values[sid] = value
        elif self.mode == "add":
            self.values[sid] += value
        else:
            self.values[sid] = value if len(self.writes) == 1 else value * 7

    # IPC-kant
    def op(self, msg, timeout=15):
        if msg.get("method") == "robot.state":
            return {"result": {"servos": {str(i): self.stance[(i - 1) % 3] for i in range(1, 19)}}}
        o = msg["op"]
        if o == "read_offsets":
            return {"ok": True, "offsets": {str(k): v for k, v in self.values.items()}}
        if o == "calibrate_offset":
            try:
                return cal.apply_offset(self, msg["servo_id"], msg["value"], msg["expect"], msg.get("confirm"), backup=BACKUP, sleep=lambda s: None)
            except ValueError as exc:
                return {"ok": False, "error": str(exc)}
        if o == "move_leg":
            return {"ok": not self.fail_move}
        raise AssertionError(o)
