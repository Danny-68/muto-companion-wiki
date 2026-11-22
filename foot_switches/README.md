# Voetcontact-schakelaars (linker poten)

Microswitches op de linker drie poten: **LF = GPIO13, LM = GPIO26, LR = GPIO19** (header-chip `gpiochip15`, interne pull-up,
active-low: 0 = ingedrukt = voet belast). GND op pin 39. De rechter drie poten zijn nog niet gemonteerd.

Toewijzing (22 nov 2026, zonder aanname gemeten): LF en LM kwamen los (0->1) bij het optillen van hun poot; LR sluit op
sta-hoogte niet betrouwbaar maar reageert tijdens het lopen netjes in de gait (bevestigd).

| Bestand | Wat |
|---|---|
| `foot_contact_test.py` | `FootContactTest`: een poot omhoog, in stapjes omlaag tot de schakelaar sluit (veilig: debounce, deadman-keepalive, stop_epoch, nooit voorbij sta-hoek + 1 stap). |
| `foot_contact_loop.py`, `foot_contact_series.py` | herhaalde cycli (CSV), hulpfuncties |
| `foot_contact_legs.py` | LF/LM/LR met automatische pin-herkenning, bewaarde sta-hoek per poot |
| `leg_pin_lift_map.py` | alleen optillen en zien welke pin loskomt (dry-run standaard) |
| `press_window.py` | handdruk-venster met piep om een schakelaar te koppelen aan een pin |
| `walk_with_contacts.py` | **50 cm lopen + schakelaars loggen**, daarna tabel en grafiek (vereist `scripts/muto_stack_start.sh min`) |
| `contact_analysis.py` | events -> contactintervallen (debounce 30 ms) -> samenvatting + PNG (PIL, geen matplotlib) |
| `*_selftest.py` | offline tests, geen hardware |
| `runs/20261122_flat/` | eerste vlakke nulmeting: 13 voetzettingen per poot, periode 0,54 s, LF+LR in fase, LM in tegenfase |

Paden gaan uit van `/home/pi` (bijv. `.foot_contact_base_<poot>.json` met de bewaarde sta-hoek) en de scripts importeren elkaar
vanuit dezelfde map. Beweeg nooit zonder eerst een dry-run en een aankondiging.

## Contact-compensatie en Python-gait (22 nov 2026)

| Bestand | Wat |
|---|---|
| `contactd.py` | host-daemon: leest GPIO13/26/19 (250 Hz), serveert `get` op `127.0.0.1:8421`, logt wissels. Nodig omdat de container geen GPIO-bibliotheek heeft. Claimt de pinnen exclusief. |
| `contact_compensator.py` | logica: een zwaaiende voet stopt met zakken zodra zijn schakelaar sluit en houdt die hoogte vast (zacht, begrensd, vastzittende schakelaar wordt genegeerd). Gebruikt door `drivers/phoenix_gait.py` (`foot_targets(contacts=...)`). |
| `phoenix_contact_selftest.py` | hele gait tegen een nagebouwd boek, met MutoLib-IK (draait in de container). |
| `ik_check.py` | offline IK-haalbaarheid per voethoogte (telt de stille "ik Error"-meldingen van MutoLib). |
| `walk_with_contacts.py` | `--gait firmware|phoenix --lift MM --speed M/S [--compensate]`: 50 cm lopen, schakelaars + servohoeken + kanteling loggen, tabel/grafiek. |

Belangrijke bevindingen:
- **Firmware-gait (`robot.move`)** heeft geen hoogte-instelling en de STM32 geeft er geen bruikbare servo-uitlezing bij (femur/tibia lezen 0 terug).
- **Python-gait** (`drivers/phoenix_driver.py`, env `PHOENIX_LIFT_MM`, 20-70 mm): ~44% langzamer bij 4,5 cm/s en 60 mm zwaai; servo-uitlezing is er grotendeels wel echt.
- **Open-loop gait tilt het lichaam op** als een voet op een boek (3 cm) terechtkomt; zichtbaar in de schakelaar-ritmes (vroege/late voetzettingen, stuiter) en in de kanteling.
- **Eerste run met compensatie** (`runs/20261122_195925_phoenix60comp`): de keten werkte, maar de compensatie greep nauwelijks in (landingen van 0-4 mm). Of ze helpt is nog onbewezen; de rechterpoten hebben nog geen schakelaar.

`runs/` bevat de gemeten runs (grafiek, schakelaar-events, looplog, kanteling).
