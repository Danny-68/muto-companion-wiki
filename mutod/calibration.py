"""Beveiligd schrijven van de gewrichtskalibratie in de STM32 (CALIBRATE 0x28). 29 nov 2026.

Dit verandert een BLIJVENDE instelling van de robot. Daarom mag het alleen:
  - voor de servo's in ALLOWED_SERVOS (proefservo 1 = RF coxa, en de linkermiddenpoot 13-15);
  - als de robot geen bewegingsopdracht heeft (dat controleert de daemon);
  - met confirm == CONFIRM_WORD;
  - als de huidige waarde in de STM32 precies gelijk is aan wat de aanvrager verwacht (expect);
  - met hoogstens MAX_STEP per keer, EN nooit verder dan MAX_FROM_BACKUP van de waarde in de back-up
    (terugzetten naar de back-upwaarde mag altijd);
  - als er een back-upbestand is (zonder back-up wordt er niets geschreven).
Na het schrijven wordt teruggelezen; klopt de uitlezing niet met de gevraagde waarde, dan is ok False (niet automatisch opnieuw).
Eenheid volgens MutoLibCore: -511..511 ~ +-45 graden (door ons nog niet geverifieerd; zie servo_calibrate.py probe).
"""
import glob
import json
import time

from . import safety

ALLOWED_SERVOS = frozenset({1, 13, 14, 15})
CONFIRM_WORD = "calibratie"
MAX_STEP = 25               # ~2,2 graden per schrijfactie
MAX_FROM_BACKUP = 100       # ~8,8 graden totaal t.o.v. de back-up
VALUE_MIN, VALUE_MAX = -511, 511
BACKUP_GLOB = "/home/pi/stm32_backup_*.json"
SETTLE_S = 0.2


def load_backup(pattern: str = BACKUP_GLOB) -> dict:
    """OUDSTE back-up (die van voor elke wijziging) -> {servo_id: waarde}. ValueError als er geen volledige is."""
    paths = sorted(glob.glob(pattern))
    if not paths:
        raise ValueError(f"geen back-up gevonden ({pattern}): er wordt niets geschreven")
    with open(paths[0]) as fh:
        raw = json.load(fh).get("servo_offsets_raw") or {}
    values = {int(k): int(v) for k, v in raw.items()}
    if sorted(values) != list(range(1, 19)):
        raise ValueError(f"back-up {paths[0]} is niet volledig (18 servo's verwacht)")
    return values


def check_request(servo_id, value, expect, current, backup, confirm):
    """Alle regels, zonder iets te schrijven. Gooit ValueError met de reden."""
    if confirm != CONFIRM_WORD:
        raise ValueError(f"bevestiging ontbreekt: confirm moet '{CONFIRM_WORD}' zijn")
    sid = safety.validate_servo_id(servo_id)
    if sid not in ALLOWED_SERVOS:
        raise ValueError(f"servo {sid} mag niet gekalibreerd worden (alleen {sorted(ALLOWED_SERVOS)})")
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError("value moet een geheel getal zijn")
    if not VALUE_MIN <= value <= VALUE_MAX:
        raise ValueError(f"value {value} buiten bereik {VALUE_MIN}..{VALUE_MAX}")
    if current != expect:
        raise ValueError(f"huidige waarde van servo {sid} is {current}, verwacht werd {expect}: niets geschreven")
    original = backup[sid]
    if value != original:
        if abs(value - current) > MAX_STEP:
            raise ValueError(f"stap {value - current:+d} is groter dan {MAX_STEP} per keer")
        if abs(value - original) > MAX_FROM_BACKUP:
            raise ValueError(f"waarde {value} ligt meer dan {MAX_FROM_BACKUP} van de back-up ({original})")
    return sid


def apply_offset(hal, servo_id, value, expect, confirm, backup=None, sleep=time.sleep):
    """Leest, controleert, schrijft een keer, leest terug. -> dict(ok, servo_id, before, requested, after, backup)."""
    backup = backup if backup is not None else load_backup()
    current = hal.read_servo_offset(safety.validate_servo_id(servo_id))
    sid = check_request(servo_id, value, expect, current, backup, confirm)
    hal.write_servo_offset(sid, value)
    sleep(SETTLE_S)
    after = hal.read_servo_offset(sid)
    return {"ok": after == value, "servo_id": sid, "before": current, "requested": value, "after": after, "backup": backup[sid]}
