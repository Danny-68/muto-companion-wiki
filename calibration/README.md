# Gewrichtskalibratie (STM32)

De STM32 bewaart per servo een kalibratie-offset (lezen 0x70, schrijven 0x28; -511..511 ~ +-45 graden volgens MutoLibCore).
Het commando **zet** de waarde (absoluut, 29 nov 2026 gemeten) en de waarde **blijft na uit- en aanzetten** (bewezen).

| Bestand | Wat |
|---|---|
| `mutod/calibration.py` | alle schrijfregels: toegestane servo's, bevestigingswoord, verwachte waarde, max stap/totaal, alleen bij stilstand, teruglezen |
| `calibration/servo_calibrate.py` | `status`, `probe-semantics`, `probe-effect`, `lm-stage A-D`, `restore` (dry-run standaard, `--go` om te schrijven) |
| `tests/mutod_calibration_selftest.py` | 19 offline checks (incl. frames byte-gelijk aan MutoLibCore) |
| `docs/calibration/` | back-up van voor elke wijziging en de stand erna |

**29 nov 2026:** linkermiddenvoet vlak gezet: servo 14 van -31 naar 3, servo 15 van -75 naar 5 (kijktest per trap). Origineel:
`docs/calibration/stm32_backup_20261128_205805.json`; terug met `servo_calibrate.py restore --go`. Het firmwareprogramma zelf zit niet
in de back-up. De paden in deze scripts gaan uit van `/home/pi` (de OUDSTE `stm32_backup_*.json` daar geldt als origineel).
