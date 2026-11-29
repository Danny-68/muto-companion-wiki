# Muto Companion

Software companion-laag voor de Yahboom Muto RS hexapod (Raspberry Pi 5 + STM32F103RCT6-baseboard, ROS2 Humble), geinspireerd op — niet gekopieerd van — Pollen Robotics' Microduck-architectuur.

Volledige status/geschiedenis: [docs/muto_companion_overdracht.md](docs/muto_companion_overdracht.md).

## Structuur

- `mutod/` — kern-daemon, enige eigenaar van `/dev/myserial`. Heeft ook alleen-lezen ops voor de STM32-gewrichtskalibratie en firmwareversie/accu (`read_offsets`, `read_info`). Protocol, HAL, veiligheid (deadman), IPC (duck-ipc-proto JSON-RPC), UDP-discovery, gedrags-state-machine.
- `drivers/` — bewegingsaansturing: `phoenix_driver.py` (Nav2/cmd_vel, PhoenixGait tripod-engine), `phoenix_gait.py` (gait-wiskunde), `mutod_client.py` (TCP-client + serial-shim voor gebruik binnen de ROS2-container).
- `perception/` — waarneming: voetcontact, gezichtsdetectie+volgen, LiDAR/dieptecamera-obstakelschatting, front-conventie.
- `navigation/` — `wander_executor.py`, de novelty-grid-wandelroutine die perceptie+gedrag+beweging combineert. Ook `walk_fwd_back.py`: een stukje vooruit en terug lopen, gemeten met odometrie en bewaakt met LiDAR (standaard dry-run, `--live` voor echt; eerste run 24 okt 2026: 0,263 m vooruit, 0,276 m terug, eind 2,6 cm van de start).
- `skills/` — YOLO-objectdetectie-pijplijn (Pi-camera -> Jetson Orin Nano -> afstand+buzzer), LLM-gestuurde skill-selectie met gesproken tekst (`yolo_snapshot_sender.py`), en lokale spraakherkenning met attentiewoord (`voice_stop_listener.py`, v2 met Silero VAD).
- `gestures/` — expressieve gebaren (`emotions.py`: curious/yes/no/excited/sad via 6-DOF lichaams-IK uit `body_pose.py`, plus het met de hand gepoteerde `sad_tuck` in `muto_poses/`), met een veilige speler die op `stop_epoch` afbreekt. Paden gaan uit van `/home/pi`.
- `dashboard/` — webdashboard (Flask, poort 8090) voor op de 5080-pc / het 7"-scherm: robotstatus, services, ROS-onderdelen, servohoeken en een camera-schakelaar Uit/Foto/Live (standaard UIT, geen beeld opgeslagen). Zie `dashboard/README.md`.
- `calibration/` — beveiligd lezen/schrijven van de STM32-gewrichtskalibratie (zie `calibration/README.md`).
- `foot_switches/` — voetcontact-microswitches op alle zes poten: optil- en zak-tests, pin-herkenning en `walk_with_contacts.py` (50 cm lopen met schakelaarlogging + grafiek). Zie `foot_switches/README.md`. Daar ook: `contactd.py` + `contact_compensator.py` (een voet stopt met zakken bij contact), gebruikt door de Python-gait in `drivers/`.
- `rl/` — Fase 7: MJCF-modelbouw voor MuJoCo-simulatie, op basis van Yahboom's eigen kinematica-broncode (niet CAD).
- `scripts/` — `muto_stack_start.sh` / `muto_stack_stop.sh`: start/stop de ROS2-stack in de container (camera, LiDAR, rf2o, EKF, YOLO-sender; start geen beweging).
- `deploy/systemd/` — systemd-eenheden voor `mutod` en de spraak-listener (zie de README daarin).
- `tests/` — offline en live zelftests per laag.
- `docs/` — de volledige, doorlopend bijgewerkte roadmap/statusbriefing.

Buiten scope van deze push: eenmalige kalibratie-/diagnose-/patch-scripts uit juni-augustus 2026 (blijven lokaal op de Pi/WSL2-machine staan, niet onderdeel van de actieve architectuur).
