# Voetcontact-schakelaars (alle zes poten)

Microswitch per poot (header-chip `gpiochip15`, interne pull-up, active-low: 0 = ingedrukt = contact), gemeenschappelijke GND op
pin 39. Toewijzing live gemeten (22 en 28 nov 2026):

| Poot | LF | LM | LR | RF | RM | RR |
|---|---|---|---|---|---|---|
| GPIO (BCM) | 13 | 26 | 19 | 16 | 21 | 20 |
| Fysieke pin | 33 | 37 | 35 | 36 | 40 | 38 |
| Sluit-hoogte, mediaan van 5 (mm boven sta-stand) | 0,7 | 4,1 | 3,3 | 0,7 | niet gesloten | 12,6 |

Servo-nummering (zoals `mutod/protocol.py`): RF 1-3, RM 4-6, RR 7-9, LR 10-12, LM 13-15, LF 16-18.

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
| `phoenix_contact_selftest.py` | hele gait tegen een nagebouwd boek (voet loopt 0,10 s achter), met MutoLib-IK (draait in de container). |
| `comp_replay.py` | speelt echte schakelaarstanden uit een run opnieuw door de compensator (zonder robot). |
| `ik_check.py` | offline IK-haalbaarheid per voethoogte (telt de stille "ik Error"-meldingen van MutoLib). |
| `walk_with_contacts.py` | `--gait firmware|phoenix --lift MM --speed M/S [--compensate]`: 50 cm lopen, schakelaars + servohoeken + kanteling loggen, tabel/grafiek. |

Belangrijke bevindingen:
- **Firmware-gait (`robot.move`)** heeft geen hoogte-instelling en de STM32 geeft er geen bruikbare servo-uitlezing bij (femur/tibia lezen 0 terug).
- **Python-gait** (`drivers/phoenix_driver.py`, env `PHOENIX_LIFT_MM`, 20-70 mm): ~44% langzamer bij 4,5 cm/s en 60 mm zwaai; servo-uitlezing is er grotendeels wel echt.
- **Open-loop gait tilt het lichaam op** als een voet op een boek (3 cm) terechtkomt; zichtbaar in de schakelaar-ritmes (vroege/late voetzettingen, stuiter) en in de kanteling.
- **Eerste run met compensatie** (`runs/20261122_195925_phoenix60comp`): de keten werkte, maar de compensatie greep nauwelijks in (landingen van 0-4 mm). Of ze helpt is nog onbewezen; de rechterpoten hebben nog geen schakelaar.

`runs/` bevat de gemeten runs (grafiek, schakelaar-events, looplog, kanteling).

## Stand 28 nov 2026: zes poten, sluit-hoogtes, voethelling

| Bestand | Wat |
|---|---|
| `leg_tilt_check.py` | kijktest: houd een poot even in een stand met meer/minder scheenbeen-helling bij gelijke voethoogte |
| `leg_stance_adjust.py` | sta-hoogte per poot aanpassen -- **let op: blijft niet staan**, zie hieronder |

- `contactd.py`, de compensator, de driver en het loopscript werken nu met **zes** poten; de compensator trekt per poot de
  sluit-hoogte van de landingshoogte af (`SWITCH_OFFSET_MM` in `drivers/phoenix_driver.py`).
- De gait heeft per poot een correctie van de neutrale voetpositie (`apply_neutral_adjust`, radiaal/hoogte; ~14 mm radiaal =
  scheenbeen ~5 graden). Actief: RM 4 mm lager, LM 17 mm radiaal (kijktest: voet staat vlak). Uit met `PHOENIX_NO_CALIB=1`.
- **Een aangepaste stilstaande houding blijft niet staan:** 0,6 s zonder commando zet de mutod-deadman `stay_put()` en de STM32
  zet zijn eigen standaardstand terug. Blijvend vlak zetten kan via de gewrichtskalibratie in de STM32 (lezen 0x70, schrijven
  0x28). Alleen lezen is gebouwd (`mutod` ops `read_offsets` en `read_info`); er is nog niets geschreven. Back-up:
  `docs/calibration/` (herstellen: elke offset terugschrijven; het firmwareprogramma zelf zit niet in de back-up).
- Nog open: loop-vergelijking met en zonder compensatie met zes poten; `mutod` verbindt niet zelf opnieuw na een USB-herverbinding.
- `runs/20261128_kalibratie/foot_contact_legs.csv`: ruwe metingen van de sluit-hoogtes.

## Stand 29 nov 2026
- `leg_watcher.py`: laat bij stilstand loshangende poten zakken tot hun schakelaar sluit (stap 2 mm, max 12 mm, nooit omhoog,
  deadman als fail-safe, stop- en kantelbewaking). Offline 14 checks met stijf-lichaam-simulator; eerste live proef op tapijt goed
  (RF 4 mm, LR 8 mm, kanteling gelijk).
- Sluit-hoogte LM na het vlak zetten via de STM32-kalibratie: 2,5 mm (was 4,1).
- `walk_with_contacts.py` bewaart de kantelmeting nu ook zonder `--compensate`.
- Run 1 (vlak, zonder compensatie) liep stabiel met een regelmatig tripod-patroon; RR-contact valt in elke stand kort weg.

### Loop-vergelijking: vlak en boek van ~3 cm, met en zonder compensatie
Telkens 50 cm, Python-gait, 60 mm voetzwaai, 4,5 cm/s. "< 3 voeten" = aandeel van de looptijd (vanaf 1 s na de start) met minder
dan drie dichte schakelaars, uit `events.csv`. De kanteling wordt maar ~2x per seconde gemeten. **Een run per instelling.**

| Run (map in `runs/`) | Situatie | Zijdrift | Roll- / pitch-bereik | < 3 voeten | Langste |
|---|---|---|---|---|---|
| `20261129_082358_phoenix60` | 1: vlak, zonder | 6,2 cm | 1,7 / 1,9 gr | 2,5% | 0,06 s |
| `20261129_092139_phoenix60comp` | 2: vlak, met (oude compensator) | 8,6 cm | 2,0 / 2,4 gr | 2,9% | 0,07 s |
| `20261129_093100_phoenix60` | boek te ver weg: pas de laatste passen erop | 8,9 cm | 2,8 / 5,3 gr | 7,4% | 0,20 s |
| `20261129_093919_phoenix60` | 3: boek, zonder | 4,1 cm | 4,8 / 6,3 gr | 38,6% | 0,65 s |
| `20261129_094158_phoenix60comp` | 4: boek, met (nieuwe compensator) | 7,8 cm | 4,3 / 6,1 gr | 23,7% | 0,52 s |

### Compensator met vertragingscorrectie
Uit run 2 bleek dat de echte voet achterloopt op de opdracht: bij het neerkomen 0,05-0,13 s (mediaan 0,10 s), en de schakelaar gaat
na het optillen pas open op zwaai 0,12-0,24. De oude versie merkte contact daardoor veel te laag op en keurde zwaaien van RR af.
Nu: oppervlak = de hoogte die 0,10 s eerder is opgedragen; "vastzittend"-venster later (zwaai 0,35-0,55); oppervlak lager dan 10 mm
wordt genegeerd; na een landing sneller omhoog. `comp_replay.py <runmap>` speelt de echte schakelaarstanden uit `compensatie.csv`
opnieuw af (run 2: oud keurt 6 zwaaien af, nieuw 0 en geen landingen).

Run 4: LF 3 landingen (28/32/18 mm vastgehouden), LM 3 (12/13/23 mm), andere poten geen. Nog niet goed: een stap van LF op het boek
werd gemist (contact pas ver in de stand), een keer bleef LF in de lucht hangen, en bij contact helemaal aan het einde van de zwaai
is de hoogteschatting gevoelig voor de aangenomen vertraging. In de eindstand is niets van de compensatie te zien: de stop-sequentie
zet alle poten terug naar neutraal.

Volgende stappen: (1) een voet zonder contact in de stand rustig laten zoeken (alleen omlaag, begrensd, standaard uit); (2) na vroeg
contact het looptempo tijdelijk verhogen, met als voorwaarde dat de andere groep pas optilt als de nieuwe voeten staan.

## Stand 29 nov 2026, middag

### Nieuw (alles standaard uit)
| Bestand | Wat | Status |
|---|---|---|
| zoeken in `contact_compensator.py` (`--search`) | voet zonder contact in de stand zakt 1 mm per tik, hooguit 15 mm | live 1 run |
| `stance_holder.py` (`--hold`) | driver houdt de sta-stand vast tot een stopopdracht; mutods deadman ongewijzigd | live bevestigd |
| `imu_leveler.py` (`--level`, `--imu`) | lichaam waterpas via de IMU, alle voeten als een vlak, hooguit 15 mm | **alleen offline getest** |
| `imu_tilt_test.py` | handkanteltest: voorkant omhoog = pitch +, linkerkant omhoog = roll - ; geen meetbare vertraging t.o.v. de schakelaars | uitgevoerd |
| `stance_hold_test.py`, `stance_driver_test.py` | metingen aan de sta-stand | uitgevoerd |
| `walk_metrics.py` | vergelijkt runs: tijd met minder dan 3 voeten contact, kanteling, zoeken | |
| `odom_still.py` | (in de container) verschuiving van de odometrie terwijl de robot stilstaat; controleren voor elke run | |

### Metingen over het boek van ~3 cm
| Run (map in `runs/`) | Instelling | < 3 voeten | Langste | Gem. roll / pitch |
|---|---|---|---|---|
| `20261129_093919_phoenix60` | zonder compensatie | 38,6% | 0,65 s | 2,5 / 2,1 gr |
| `20261129_135127_phoenix60` | zonder compensatie | 37,1% | 0,51 s | 2,3 / 2,6 gr |
| `20261129_094158_phoenix60comp` | compensatie | 23,7% | 0,52 s | 2,1 / 1,9 gr |
| `20261129_134516_phoenix60comp` | compensatie | 29,5% | 0,76 s | 2,1 / 1,8 gr |
| `20261129_134140_phoenix60compzoek` | compensatie + zoeken | 29,5% | 0,62 s | 1,7 / 2,1 gr |
| `20261129_143454_phoenix60compvast` | compensatie + vasthouden (recht beginnen) | 31,7% | 0,50 s | 1,2 / 2,7 gr |

`20261129_142623_phoenix60compvast` is **ongeldig**: de rf2o-odometrie verschoof in stilstand 0,65 m per 15 s (na herstart van de stack
5 mm). Compensatie geeft meer steun dan niets; daarna is geen verbetering aangetoond. De spreiding tussen gelijke runs (~6
procentpunt) is even groot als de gezochte effecten.

### Bevinding sta-stand
0,6 s na de laatste opdracht geeft mutod `stay_put()`; de STM32 zet dan RF, RR en LM terug in zijn standaardstand (voet 5-8 mm
hoger), RM, LR en LF blijven staan (`runs/20261129_135641_stand`). `MutoLib` stuurt een ongewijzigde stand niet opnieuw.

### Open problemen
1. De compensator vergeet de vastgehouden hoogte bij elke zwaai en grijpt maar 1-3 keer per loop in.
2. De eerste stap van LF op het boek wordt te hoog vastgehouden (37 mm op ~3 cm, drie keer gezien).
3. Oorzaak van voeten die pas ~0,4 s in de stand of helemaal niet contact maken is niet onderzocht.
4. De pootgroepen tillen op de klok op, ongeacht de steun.
5. "muto stop" stopt de Python-gait niet tijdens het lopen; mutod verbindt niet zelf opnieuw na een USB-uitval van het onderstel.

**Volgende stap:** eerst verder onderzoek naar looprobots met druk- of contactsensoren (zespoten, viervoeters/robothonden, Microduck)
en hun softwaremechanismen, en wat daarvan bij dit project past; daarna pas weer bouwen of meten.

