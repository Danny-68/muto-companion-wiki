# Muto dashboard

Webdashboard op de Pi, bedoeld om in een browser te bekijken (bv. op de 5080-pc, ook op een 7\"-aanraakscherm).

    python3 dashboard/server.py        # poort 8090  ->  http://<ip-van-de-pi>:8090
    python3 dashboard/selftest.py      # offline logictest, geen camera/Docker/robot nodig

- Alleen LEZEN, behalve de camera-schakelaar. Het dashboard stuurt de robot nooit aan.
- Camera: **Uit** (standaard) / **Foto** (schakelt na 120 s stilte uit) / **Live** (na 600 s uit). De camera loopt via `astra_camera` + `cam_worker.py` in de `humble_run`-container; beeld wordt niet opgeslagen. De astra-driver wordt alleen gestopt als het dashboard hem zelf gestart heeft.
- Vereist: het USB-apparaat `2bc5:060f` (diepte) naast `2bc5:050f` (kleur). Ontbreekt die na een reboot, dan meldt het dashboard dat en helpt de camerakabel er even uit en weer in steken.
- Geen inlog: iedereen op het lokale netwerk kan het openen en de camera aanzetten.
- Draaien als service: `deploy/systemd/muto-dashboard.service`.
