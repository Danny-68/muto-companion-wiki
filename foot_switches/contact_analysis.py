#!/usr/bin/env python3
"""contact_analysis.py -- voetcontact-schakelaars tijdens een loop: events -> contactintervallen -> samenvatting + grafiek.

Schakelaar-logica: active-low met pull-up, 0 = ingedrukt = voet belast (contact), 1 = los. Een event is (t_unix, pin, waarde)
bij elke verandering; de eerste rij per pin is de beginstand. Debounce: gaten korter dan DEBOUNCE_S binnen een contact worden
dichtgemaakt en contacten korter dan DEBOUNCE_S verdwijnen (stuiter / een kort tikje).

    python3 contact_analysis.py --selftest     # offline: nagebootste data, geen hardware
"""
import csv
import statistics
import sys

DEBOUNCE_S = 0.03
LEG_PINS = {"LF": 13, "LM": 26, "LR": 19}      # 22 nov 2026: LF/LM gemeten met optillen; LR=19 op eliminatie + handdruk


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


def overlap_pct(a, b, t_start, t_end):
    """Hoeveel procent van het venster beide poten tegelijk contact hebben (gelijk lopen in de gait = hoog)."""
    tot = 0.0
    for x0, x1 in a:
        for y0, y1 in b:
            tot += max(0.0, min(x1, y1) - max(x0, y0))
    return 100.0 * tot / (t_end - t_start) if t_end > t_start else 0.0


def draw_png(path, leg_intervals, t_start, t_end, progress=None, title=""):
    """Banen per poot (gevuld = contact) + afgelegde afstand. progress = [(t, afgelegd_m)]."""
    from PIL import Image, ImageDraw, ImageFont
    W, H, L, R, T = 1400, 150 + 90 * len(leg_intervals) + (170 if progress else 0), 90, 30, 60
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
    colors = {"LF": (31, 119, 180), "LM": (255, 127, 14), "LR": (44, 160, 44)}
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
    print(f"\n{'ALLES OK' if fails == 0 else f'{fails} FOUT(EN)'}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(selftest() if "--selftest" in sys.argv else print(__doc__) or 0)
