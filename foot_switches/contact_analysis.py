#!/usr/bin/env python3
"""contact_analysis.py -- voetcontact-schakelaars tijdens een loop: events -> contactintervallen -> samenvatting + grafiek.

Schakelaar-logica: active-low met pull-up, 0 = ingedrukt = voet belast (contact), 1 = los. Een event is (t_unix, pin, waarde)
bij elke verandering; de eerste rij per pin is de beginstand. Debounce: gaten korter dan DEBOUNCE_S binnen een contact worden
dichtgemaakt en contacten korter dan DEBOUNCE_S verdwijnen (stuiter / een kort tikje).

    python3 contact_analysis.py --selftest     # offline: nagebootste data, geen hardware
"""
import csv
import math
import statistics
import sys

DEBOUNCE_S = 0.03
LEG_PINS = {"LF": 13, "LM": 26, "LR": 19, "RF": 16, "RM": 21, "RR": 20}   # alle zes live bevestigd op 28 nov 2026
TRIPODS = (("LF", "LR", "RM"), ("RF", "RR", "LM"))                                 # groepen die in de tripod-gait samen staan


def read_events(path):
    """-> {pin: [(t, waarde), ...]} uit een CSV met kolommen t_unix,pin,waarde."""
    ev = {}
    with open(path) as fh:
        for row in csv.DictReader(fh):
            ev.setdefault(int(row["pin"]), []).append((float(row["t_unix"]), int(row["waarde"])))
    return ev


def contact_intervals(events, t_start, t_end, debounce_s=DEBOUNCE_S):
    """events = [(t, waarde)] gesorteerd (eerste = beginstand). -> lijst (t_on, t_off) met waarde 0, geknipt op [t_start, t_end]."""
    iv, cur_on, state = [], None, 1
    for t, v in events:
        if v == 0 and state != 0:
            cur_on = t
        elif v != 0 and state == 0 and cur_on is not None:
            iv.append([cur_on, t]); cur_on = None
        state = v
    if state == 0 and cur_on is not None:
        iv.append([cur_on, t_end])
    merged = []
    for a, b in iv:                                    # korte gaten dichtmaken
        if merged and a - merged[-1][1] < debounce_s:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    out = []
    for a, b in merged:                                # korte contacten laten vervallen, knippen op het venster
        a, b = max(a, t_start), min(b, t_end)
        if b - a >= debounce_s:
            out.append((a, b))
    return out


def summarize(intervals, t_start, t_end):
    dur = t_end - t_start
    on = sum(b - a for a, b in intervals)
    downs = [a for a, _ in intervals]
    periods = [y - x for x, y in zip(downs, downs[1:])]
    return {"contact_pct": 100.0 * on / dur if dur > 0 else 0.0, "touchdowns": len(intervals),
            "mean_contact_s": statistics.fmean([b - a for a, b in intervals]) if intervals else None,
            "mean_period_s": statistics.fmean(periods) if periods else None}


def anomalies(intervals, early_s=0.25, bounce_gap_s=0.15):
    """Afwijkingen in het ritme van een poot. intervals = [(t_on, t_off)]. Periode = tijd tussen twee voetzettingen;
    VROEG = voetzetting meer dan early_s eerder dan de mediane periode (voet raakte iets hogers), LAAT = meer dan early_s later
    (voet bleef in de lucht / zocht grond), STUITER = twee contacten met minder dan bounce_gap_s ertussen (voet kaatst terug)."""
    downs = [a for a, _ in intervals]
    periods = [y - x for x, y in zip(downs, downs[1:])]
    out = {"early": [], "late": [], "bounce": [], "median_period": None}
    bounces = [i for i in range(len(intervals) - 1) if intervals[i + 1][0] - intervals[i][1] < bounce_gap_s]
    out["bounce"] = [(intervals[i][1], intervals[i + 1][0] - intervals[i][1]) for i in bounces]
    clean = [(intervals[i + 1][0] - intervals[i][0]) for i in range(len(intervals) - 1) if i not in bounces and i - 1 not in bounces]
    if len(clean) < 3:
        return out
    P = statistics.median(clean)
    out["median_period"] = P
    for i in range(len(intervals) - 1):
        if i in bounces or i - 1 in bounces:
            continue
        per = intervals[i + 1][0] - intervals[i][0]
        if per < P - early_s:
            out["early"].append((intervals[i + 1][0], per, per - P))
        elif per > P + early_s:
            out["late"].append((intervals[i + 1][0], per, per - P))
    return out


def tripod_overlap(intervals_by_leg, t0, t1):
    """-> (gemiddelde % overlap tussen poten BINNEN dezelfde tripod-groep, gemiddelde % TUSSEN de groepen). Bij een nette
    tripod-gait is binnen veel groter dan tussen. Poten zonder data tellen niet mee."""
    have = [l for l, iv in intervals_by_leg.items() if iv]
    group = {l: i for i, g in enumerate(TRIPODS) for l in g}
    same, other = [], []
    for i, a in enumerate(have):
        for b in have[i + 1:]:
            (same if group[a] == group[b] else other).append(overlap_pct(intervals_by_leg[a], intervals_by_leg[b], t0, t1))
    mean = lambda v: statistics.fmean(v) if v else None
    return mean(same), mean(other)


def overlap_pct(a, b, t_start, t_end):
    """Hoeveel procent van het venster beide poten tegelijk contact hebben (gelijk lopen in de gait = hoog)."""
    tot = 0.0
    for x0, x1 in a:
        for y0, y1 in b:
            tot += max(0.0, min(x1, y1) - max(x0, y0))
    return 100.0 * tot / (t_end - t_start) if t_end > t_start else 0.0



# -- voethoogte uit servo-telemetrie ---------------------------------------------------------------------------------
L2, L3 = 72.60, 134.5                       # femur- en tibia-lengte (phoenix_gait.py)
LEG_SERVOS = {"LF": (16, 17, 18), "LM": (13, 14, 15), "LR": (10, 11, 12),
              "RF": (1, 2, 3), "RM": (4, 5, 6), "RR": (7, 8, 9)}                    # mutod/protocol.LEG_SERVO_IDS


def foot_z(femur_deg, tibia_deg):
    """Hoogte van de voet t.o.v. het femur-gewricht in mm, uit de hoeken zoals robot.state ze geeft (zelfde formule als
    foot_contact_series.foot_z; controle: sta [-36,-19] -> optillen [-51,-9] = +42,4 mm)."""
    F, T = math.radians(-femur_deg), math.radians(tibia_deg)
    return L2 * math.sin(F) + L3 * math.sin(F + T - math.pi / 2)


def lift_from_telemetry(samples, t_ref_end, t0, t1):
    """samples = [(t_unix, [18 hoeken, servo 1..18])]. Referentie = mediaan van de metingen voor t_ref_end (robot staat stil);
    tijdens [t0, t1] (het lopen): piek boven de sta-hoogte, p90, en piek-tot-piek. Per poot. n_walk is klein (telemetrie
    loopt tijdens bewegen op ~2 Hz), dus de piek is een ondergrens: een gemist hoogste punt wordt niet gezien."""
    out = {}
    for leg, (a, b, c) in LEG_SERVOS.items():
        ref = [foot_z(ang[b - 1], ang[c - 1]) for t, ang in samples if t < t_ref_end]
        walk = [foot_z(ang[b - 1], ang[c - 1]) for t, ang in samples if t0 <= t <= t1]
        if not ref or not walk:
            out[leg] = {"n_ref": len(ref), "n_walk": len(walk), "peak_mm": None, "p90_mm": None, "p2p_mm": None}
            continue
        zeros = sum(1 for t, ang in samples if t0 <= t <= t1 and ang[b - 1] == 0 and ang[c - 1] == 0)
        if zeros >= 0.25 * len(walk):      # firmware-gait: de STM32 meldt dan femur 0 / tibia 0 terug = geen echte uitlezing
            out[leg] = {"n_ref": len(ref), "n_walk": len(walk), "peak_mm": None, "p90_mm": None, "p2p_mm": None,
                        "invalid": f"{zeros}/{len(walk)} metingen femur=0 en tibia=0 (geen echte uitlezing)"}
            continue
        z0 = statistics.median(ref)
        d = sorted(z - z0 for z in walk)
        out[leg] = {"n_ref": len(ref), "n_walk": len(walk), "peak_mm": d[-1], "p90_mm": d[int(0.9 * (len(d) - 1))],
                    "p2p_mm": max(walk) - min(walk)}
    return out


def read_rows(path):
    with open(path) as fh:
        return list(csv.DictReader(fh))


def comp_summary(rows, t0, t1):
    """rows = compensatie.csv van de driver (50 Hz). -> per poot: aantal landingen (planted 0->1), grootste vastgehouden hoogte,
    en het aandeel metingen zonder verse contactgegevens (dan liep die poot open-loop)."""
    out = {}
    for leg in LEG_PINS:
        if rows and f"{leg}_geland" not in rows[0]:
            continue      # oudere log met minder poten
        prev, n, hmax, nocontact, tot = 0, 0, 0.0, 0, 0
        zk = f"{leg}_zoek_mm"
        has_search = bool(rows) and zk in rows[0]
        searches, smax, sprev = 0, 0.0, 0.0
        for r in rows:
            t = float(r["t_unix"])
            if not (t0 <= t <= t1):
                continue
            tot += 1
            planted = int(r[f"{leg}_geland"])
            if planted and not prev:
                n += 1
            prev = planted
            hmax = max(hmax, float(r[f"{leg}_hold_mm"]))
            nocontact += 1 if r[f"{leg}_contact"] == "" else 0
            if has_search:
                depth = float(r[zk])
                if depth > 0 and sprev == 0:
                    searches += 1
                sprev, smax = depth, max(smax, depth)
        out[leg] = {"landings": n, "hold_max_mm": hmax, "stale_pct": 100.0 * nocontact / tot if tot else None, "ticks": tot,
                    "searches": searches if has_search else None, "search_max_mm": smax if has_search else None}
    return out


def attitude_summary(rows, t_ref_end, t0, t1):
    """rows = kanteling.csv (roll/pitch/yaw in graden, ~2 Hz). Referentie = mediaan voor t_ref_end; geeft de grootste afwijking
    tijdens het lopen en wanneer (t - t0 in s)."""
    ref = [(float(r["roll_deg"]), float(r["pitch_deg"])) for r in rows if float(r["t_unix"]) < t_ref_end]
    walk = [(float(r["t_unix"]), float(r["roll_deg"]), float(r["pitch_deg"])) for r in rows if t0 <= float(r["t_unix"]) <= t1]
    if not ref or not walk:
        return None
    r0, p0 = statistics.median(a for a, _ in ref), statistics.median(b for _, b in ref)
    dr = max(walk, key=lambda w: abs(w[1] - r0))
    dp = max(walk, key=lambda w: abs(w[2] - p0))
    return {"n": len(walk), "roll_ref": r0, "pitch_ref": p0, "roll_dev": dr[1] - r0, "roll_t": dr[0] - t0,
            "pitch_dev": dp[2] - p0, "pitch_t": dp[0] - t0,
            "roll_range": max(w[1] for w in walk) - min(w[1] for w in walk),
            "pitch_range": max(w[2] for w in walk) - min(w[2] for w in walk)}


def draw_png(path, leg_intervals, t_start, t_end, progress=None, title="", attitude=None):
    """Banen per poot (gevuld = contact) + afgelegde afstand. progress = [(t, afgelegd_m)]."""
    from PIL import Image, ImageDraw, ImageFont
    W, H, L, R, T = 1400, 150 + 90 * len(leg_intervals) + (170 if progress else 0) + (170 if attitude else 0), 90, 30, 60
    img = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(img)
    try:
        f, fb = ImageFont.load_default(size=15), ImageFont.load_default(size=20)
    except TypeError:
        f = fb = ImageFont.load_default()
    span = max(t_end - t_start, 1e-6)
    x = lambda t: L + (t - t_start) / span * (W - L - R)
    d.text((L, 15), title or "Voetcontact tijdens de loop (gevuld = schakelaar dicht = voet belast)", fill="black", font=fb)
    y = T
    colors = {"LF": (31, 119, 180), "LM": (255, 127, 14), "LR": (44, 160, 44),
              "RF": (148, 103, 189), "RM": (214, 39, 40), "RR": (140, 86, 75)}
    for leg, iv in leg_intervals.items():
        d.rectangle([L, y, W - R, y + 60], outline=(200, 200, 200))
        for a, b in iv:
            d.rectangle([x(a), y + 4, max(x(b), x(a) + 1), y + 56], fill=colors.get(leg, (90, 90, 90)))
        d.text((10, y + 22), leg, fill="black", font=fb)
        y += 90
    if progress:
        d.rectangle([L, y, W - R, y + 130], outline=(200, 200, 200))
        top = max(max(p for _, p in progress), 0.05)
        pts = [(x(t), y + 125 - 120 * max(p, 0) / top) for t, p in progress if t_start <= t <= t_end]
        if len(pts) > 1:
            d.line(pts, fill=(120, 40, 160), width=3)
        d.text((10, y + 50), "afstand", fill="black", font=f)
        d.text((L + 5, y + 4), f"max {top:.2f} m", fill=(120, 40, 160), font=f)
        y += 150
    if attitude:                                      # [(t, roll, pitch)] graden t.o.v. de beginstand
        d.rectangle([L, y, W - R, y + 130], outline=(200, 200, 200))
        amp = max(3.0, max(max(abs(r), abs(pp)) for _, r, pp in attitude))
        mid = y + 65
        d.line([L, mid, W - R, mid], fill=(220, 220, 220))
        for idx, col in ((1, (200, 60, 60)), (2, (40, 100, 200))):
            pts = [(x(a[0]), mid - 60 * a[idx] / amp) for a in attitude if t_start <= a[0] <= t_end]
            if len(pts) > 1:
                d.line(pts, fill=col, width=3)
        d.text((10, y + 40), "kanteling", fill="black", font=f)
        d.text((L + 5, y + 4), f"rood = roll, blauw = pitch (+-{amp:.0f} graden t.o.v. begin)", fill="black", font=f)
        y += 150
    for k in range(int(span) + 1):                    # tijdas per seconde
        xx = x(t_start + k)
        d.line([xx, y - 10, xx, y], fill="black")
        d.text((xx - 6, y + 2), f"{k}", fill="black", font=f)
    d.text((W // 2 - 40, y + 24), "tijd (s)", fill="black", font=f)
    img.save(path)
    return path


def selftest():
    import os
    import tempfile
    fails = 0

    def check(name, cond):
        nonlocal fails
        print(f"[{'OK  ' if cond else 'FAIL'}] {name}")
        fails += 0 if cond else 1
    # LF: 0,2 s contact elke 0,6 s (5x vanaf t=1.0), plus een stuiter-tikje van 10 ms en een gat van 10 ms
    ev = [(0.0, 1)]
    for k in range(5):
        t0 = 1.0 + 0.6 * k
        ev += [(t0, 0), (t0 + 0.2, 1)]
    ev += [(4.5, 0), (4.51, 1)]                         # 10 ms tik: moet vervallen
    iv = contact_intervals(ev, 0.0, 5.0)
    check("1 vijf echte contacten, 10 ms tikje vervalt", len(iv) == 5 and all(abs((b - a) - 0.2) < 1e-9 for a, b in iv))
    ev2 = [(0.0, 1), (1.0, 0), (1.1, 1), (1.105, 0), (1.3, 1)]
    iv2 = contact_intervals(ev2, 0.0, 2.0)
    check("2 gat van 5 ms binnen een contact wordt dichtgemaakt (1 contact van 1,0 tot 1,3)", len(iv2) == 1 and abs(iv2[0][1] - 1.3) < 1e-9)
    check("3 contact dat bij het einde nog dicht is wordt geknipt op t_end", contact_intervals([(0.0, 1), (4.0, 0)], 0.0, 5.0) == [(4.0, 5.0)])
    check("4 begonnen met contact (beginstand 0) telt vanaf t_start", contact_intervals([(0.0, 0), (1.0, 1)], 0.5, 5.0) == [(0.5, 1.0)])
    s = summarize(iv, 0.0, 5.0)
    check("5 samenvatting: 5 touchdowns, 20 % contact, periode 0,6 s, duur 0,2 s",
          s["touchdowns"] == 5 and abs(s["contact_pct"] - 20.0) < 1e-6 and abs(s["mean_period_s"] - 0.6) < 1e-9 and abs(s["mean_contact_s"] - 0.2) < 1e-9)
    shifted = [(a + 0.3, b + 0.3) for a, b in iv]
    check("6 overlap: dezelfde poot 20 %, 0,3 s verschoven (anti-fase) 0 %", abs(overlap_pct(iv, iv, 0, 5) - 20.0) < 1e-6 and overlap_pct(iv, shifted, 0, 5) == 0.0)
    check("7 geen events -> geen contact, geen deling door nul", contact_intervals([(0.0, 1)], 0, 5) == [] and summarize([], 0, 5)["touchdowns"] == 0)
    d = tempfile.mkdtemp()
    csvp = os.path.join(d, "e.csv")
    with open(csvp, "w") as fh:
        fh.write("t_unix,pin,waarde\n")
        fh.write("1.0,13,1\n1.5,13,0\n2.0,13,1\n")
    check("8 CSV inlezen", read_events(csvp) == {13: [(1.0, 1), (1.5, 0), (2.0, 1)]})
    png = draw_png(os.path.join(d, "g.png"), {"LF": iv, "LM": shifted, "LR": []}, 0.0, 5.0, progress=[(t / 10, t / 100) for t in range(50)])
    from PIL import Image
    im = Image.open(png)
    check("9 grafiek geschreven en geldig PNG", im.size[0] == 1400 and im.size[1] > 300)
    # -- voethoogte uit telemetrie --
    check("10 foot_z: optillen sta->omhoog = 42,4 mm (zelfde als foot_contact_series)", abs(foot_z(-51, -9) - foot_z(-36, -19) - 42.4) < 0.1)
    base = [0, -36, -19] * 6
    samples = [(t / 10.0, list(base)) for t in range(0, 5)]                       # 0,0-0,4 s staan stil
    for k in range(20):                                                           # 1,0-... s lopen: LF femur zwaait -36..-51, tibia -19..-9
        ph = (math.sin(k * 0.9) + 1) / 2
        ang = list(base)
        ang[15] = 0                                                               # coxa LF (servo 16) = index 15
        ang[16], ang[17] = -36 - 15 * ph, -19 + 10 * ph                           # servo 17 en 18 = femur, tibia van LF
        samples.append((1.0 + k * 0.5, ang))
    lf = lift_from_telemetry(samples, 0.5, 1.0, 11.0)["LF"]
    check("11 LF-piek ~ 42 mm boven sta-hoogte, 20 metingen", lf["n_walk"] == 20 and 30 < lf["peak_mm"] <= 42.5 and lf["n_ref"] == 5)
    check("12 poot die niet beweegt: piek 0", abs(lift_from_telemetry(samples, 0.5, 1.0, 11.0)["LM"]["peak_mm"]) < 1e-9)
    check("13 zonder referentie/lopen: None i.p.v. een fout", lift_from_telemetry([], 0.5, 1.0, 2.0)["LF"]["peak_mm"] is None)
    inv = [(0.1 * k, [0, 0, 0] * 6) for k in range(12)]                          # firmware-gait: alles 0
    check("14 femur=0/tibia=0 tijdens het lopen wordt als ONGELDIG herkend, geen nepcijfers",
          lift_from_telemetry([(0.0, list(base))] + inv, 0.05, 0.1, 1.1)["LF"].get("invalid") is not None
          and lift_from_telemetry([(0.0, list(base))] + inv, 0.05, 0.1, 1.1)["LF"]["peak_mm"] is None)
    # -- afwijkingen in het ritme --
    iv_a = [(1.0 + 1.6 * k, 1.8 + 1.6 * k) for k in range(8)]                     # regelmatig, periode 1,6 s
    check("15 regelmatig ritme: geen afwijkingen", not anomalies(iv_a)["early"] and not anomalies(iv_a)["late"] and not anomalies(iv_a)["bounce"])
    iv_b = list(iv_a); iv_b[4] = (iv_a[4][0] - 0.5, iv_a[4][1] - 0.5)              # voetzetting 5 komt 0,5 s te vroeg
    an = anomalies(iv_b)
    check("16 een te vroege voetzetting wordt gevonden (en de erop volgende periode is dan te lang)",
          len(an["early"]) == 1 and abs(an["early"][0][0] - iv_b[4][0]) < 1e-9 and an["early"][0][2] < -0.4)
    iv_c = list(iv_a[:3]) + [(iv_a[3][0], iv_a[3][0] + 0.3), (iv_a[3][0] + 0.4, iv_a[3][1])] + list(iv_a[4:])   # gat van 0,1 s = stuiter
    check("17 stuiter (gat < 0,15 s) wordt gevonden, en geeft geen vals vroeg/laat-alarm", len(anomalies(iv_c)["bounce"]) == 1 and not anomalies(iv_c)["early"])
    check("18 te weinig metingen: geen oordeel, geen crash", anomalies(iv_a[:2])["median_period"] is None)
    # -- compensatie- en kantelsamenvatting --
    crow = lambda t, lf, hold, c: {"t_unix": str(t), "LR_geland": "0", "LR_hold_mm": "0", "LR_contact": "",
                                  "LM_geland": "0", "LM_hold_mm": "0", "LM_contact": "",
                                  "LF_geland": str(lf), "LF_hold_mm": str(hold), "LF_contact": str(c)}
    rws = ([crow(1.0 + 0.02 * k, 0, 0, 0) for k in range(10)] + [crow(1.2 + 0.02 * k, 1, 24.0, 1) for k in range(30)]
           + [crow(1.8 + 0.02 * k, 0, 0, 0) for k in range(10)])
    cs = comp_summary(rws, 0.0, 5.0)
    zr = [dict(r, LF_zoek_mm=str(v), LM_zoek_mm="0", LR_zoek_mm="0", RF_zoek_mm="0", RM_zoek_mm="0", RR_zoek_mm="0")
          for r, v in zip(rws * 6, (0, 1, 7, 0, 3, 0))]
    for i, r in enumerate(zr):
        r["t_unix"] = str(i * 0.5)
    zs = comp_summary(zr, 0.0, 5.0)
    check("25 zoek-samenvatting: twee keer gezocht, diepste 7 mm; log zonder zoek-kolom geeft None",
          zs["LF"]["searches"] == 2 and zs["LF"]["search_max_mm"] == 7.0 and cs["LF"]["searches"] is None)
    check("19b oude log met drie poten: geen fout, alleen die drie", sorted(cs) == ["LF", "LM", "LR"])
    check("19 compensatie-samenvatting: LF 1 landing, hold 24 mm; LM/LR 100 % zonder contactgegevens",
          cs["LF"]["landings"] == 1 and cs["LF"]["hold_max_mm"] == 24.0 and cs["LM"]["stale_pct"] == 100.0 and cs["LF"]["stale_pct"] == 0.0)
    arow = lambda t, r, pp: {"t_unix": str(t), "roll_deg": str(r), "pitch_deg": str(pp), "yaw_deg": "0"}
    at = attitude_summary([arow(0.0, 1.0, 2.0), arow(0.5, 1.0, 2.0), arow(2.0, 1.5, 2.0), arow(3.0, 4.0, 5.5), arow(4.0, 1.2, 2.0)], 1.0, 1.5, 4.5)
    check("20 kanteling: grootste roll-afwijking 3 graden op t=1,5 s, pitch +3,5",
          at is not None and abs(at["roll_dev"] - 3.0) < 1e-9 and abs(at["pitch_dev"] - 3.5) < 1e-9 and abs(at["roll_t"] - 1.5) < 1e-9)
    check("21 kanteling zonder referentie of zonder loop: None", attitude_summary([], 1.0, 1.5, 4.5) is None)
    from PIL import Image as _I
    _png = draw_png(os.path.join(tempfile.mkdtemp(), "a.png"), {"LF": []}, 0.0, 5.0, attitude=[(0.0, 0.0, 0.0), (1.0, 2.0, -1.0), (2.0, 3.5, 4.0)])
    check("22 grafiek met kantelbaan wordt geschreven", _I.open(_png).size[0] == 1400)
    a_ = [(1.0 + 1.6 * k, 1.8 + 1.6 * k) for k in range(5)]
    b_ = [(1.8 + 1.6 * k, 2.6 + 1.6 * k) for k in range(5)]
    tri = {"LF": a_, "LR": a_, "RM": a_, "RF": b_, "RR": b_, "LM": b_}
    same, other = tripod_overlap(tri, 1.0, 9.0)
    check("23 ideale tripod: overlap binnen de groep hoog (~50 %), tussen de groepen 0", same > 45 and other < 1e-6)
    six = draw_png(os.path.join(tempfile.mkdtemp(), "6.png"), tri, 0.0, 10.0)
    check("24 grafiek met zes banen", _I.open(six).size[1] >= 150 + 90 * 6)
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(selftest() if "--selftest" in sys.argv else print(__doc__) or 0)
