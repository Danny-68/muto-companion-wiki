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
