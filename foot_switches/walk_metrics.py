#!/usr/bin/env python3
"""walk_metrics.py -- vergelijk loopruns: aandeel van de tijd met minder dan drie voeten contact, kanteling en zoekresultaat.

    python3 walk_metrics.py walk_runs/<run> [walk_runs/<run> ...]

Venster: van 1 s na de start tot het einde van de loop (walk_log.csv). Kanteling = afwijking van de stand vlak voor de start.
"""
import csv, statistics as st, sys

PINS = {13: 'LF', 26: 'LM', 19: 'LR', 16: 'RF', 21: 'RM', 20: 'RR'}
LEGS = ['RF', 'RM', 'RR', 'LR', 'LM', 'LF']


def read(p):
    with open(p) as f:
        return list(csv.DictReader(f))


def metrics(d):
    ev = sorted((float(r['t_unix']), int(r['pin']), int(r['waarde'])) for r in read(d + '/events.csv'))
    w = read(d + '/walk_log.csv')
    t0, t1 = float(w[0]['t_unix']), float(w[-1]['t_unix'])
    state = {p: 0 for p in PINS}
    i = n = few = run = longest = 0
    t = t0 + 1.0
    while t < t1:
        while i < len(ev) and ev[i][0] <= t:
            state[ev[i][1]] = ev[i][2]
            i += 1
        c = sum(1 for v in state.values() if v == 0)
        n += 1
        if c < 3:
            few, run = few + 1, run + 1
            longest = max(longest, run)
        else:
            run = 0
        t += 0.01
    k = [(float(x['t_unix']), float(x['roll_deg']), float(x['pitch_deg'])) for x in read(d + '/kanteling.csv')]
    base = [x for x in k if x[0] < t0 - 0.3] or k[:1]
    r0, p0 = st.mean(x[1] for x in base), st.mean(x[2] for x in base)
    s = [(x[0] - t0, x[1] - r0, x[2] - p0) for x in k if t0 + 3 <= x[0] <= t1 + 0.5]
    out = {'few': 100 * few / n, 'longest': longest / 100, 'drift': 100 * float(w[-1]['zijwaarts_m']),
           'roll': st.mean(abs(x[1]) for x in s), 'pitch': st.mean(abs(x[2]) for x in s),
           'rollmax': max(abs(x[1]) for x in s), 'pitchmax': max(abs(x[2]) for x in s), 'search': None, 'dt': None}
    try:
        fast = [(float(x['t_unix']), float(x['roll_deg']), float(x['pitch_deg']), x['corr_roll'], x['corr_pitch'])
                for x in read(d + '/imu_snel.csv')]
    except OSError:
        fast = []
    fb = [x for x in fast if t0 - 1.0 <= x[0] < t0 - 0.05]
    fw = [x for x in fast if t0 + 3 <= x[0] <= t1]
    if fb and fw:       # snelle IMU-log (15x per seconde): referentie = laatste seconde voor de start
        fr, fp = st.mean(x[1] for x in fb), st.mean(x[2] for x in fb)
        out['imu'] = {'hz': len(fw) / (fw[-1][0] - fw[0][0]), 'roll': st.mean(abs(x[1] - fr) for x in fw),
                      'pitch': st.mean(abs(x[2] - fp) for x in fw), 'rollmax': max(abs(x[1] - fr) for x in fw),
                      'pitchmax': max(abs(x[2] - fp) for x in fw),
                      'corr': max([max(abs(float(x[3])), abs(float(x[4]))) for x in fast if x[3] != ''] or [None], key=lambda v: v or 0)}
    try:
        rows = read(d + '/compensatie.csv')
    except OSError:
        return out
    tt = [float(r['t_unix']) for r in rows]
    dt = [1000 * (b - a) for a, b in zip(tt, tt[1:])]
    out['dt'] = (st.median(dt), max(dt), sum(x > 25 for x in dt), len(dt))
    if rows and 'LF_zoek_mm' in rows[0]:
        res = {}
        for leg in LEGS:
            eps, j = [], 0
            while j < len(rows):
                if float(rows[j][leg + '_zoek_mm']) > 0:
                    seg = []
                    while j < len(rows) and rows[j][leg + '_zwaai'] == '':
                        seg.append(rows[j])
                        j += 1
                    first = next(x for x, r in enumerate(seg) if float(r[leg + '_zoek_mm']) > 0)
                    depth = max(float(r[leg + '_zoek_mm']) for r in seg)
                    found = any(r[leg + '_contact'] == '1' for r in seg[first:])
                    eps.append((round(float(seg[first]['t_unix']) - t0, 1), depth, found))
                j += 1
            res[leg] = eps
        out['search'] = res
    return out


if __name__ == '__main__':
    for d in sys.argv[1:]:
        m = metrics(d.rstrip('/'))
        print(f"{d.rstrip('/').split('/')[-1]}: <3 voeten {m['few']:.1f}% (langste {m['longest']:.2f} s) | gem. kanteling 3 s-einde: roll {m['roll']:.1f} "
              f"pitch {m['pitch']:.1f} gr (max {m['rollmax']:.1f} / {m['pitchmax']:.1f}) | zijdrift {m['drift']:.1f} cm"
              + (f" | gait-tik mediaan {m['dt'][0]:.0f} max {m['dt'][1]:.0f} ms, >25 ms {m['dt'][2]}/{m['dt'][3]}" if m['dt'] else ""))
        if m.get('imu'):
            i = m['imu']
            print(f"   IMU {i['hz']:.0f} Hz, 3 s-einde: gem. roll {i['roll']:.2f} pitch {i['pitch']:.2f} gr (max {i['rollmax']:.1f} / {i['pitchmax']:.1f})"
                  + (f" | grootste waterpas-correctie {i['corr']:.1f} gr" if i['corr'] is not None else ""))
        if m['search'] is not None:
            tot = [e for v in m['search'].values() for e in v]
            print(f"   zoeken: {len(tot)}x, contact gevonden {sum(e[2] for e in tot)}x | per poot (tijd s, mm, gevonden): "
                  + "; ".join(f"{leg} " + ",".join(f"{t}/{dp:.0f}{'v' if f else 'x'}" for t, dp, f in v) for leg, v in m['search'].items() if v))
