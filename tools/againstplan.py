# One recorded flight against the plan it was flying, in every channel the plan
# states.
#
# The recorder carries the gap rather than the plan itself - plan_dh, plan_dv,
# plan_dcross are flown minus planned - so the reference is reconstructed here by
# subtraction. That is exact, not an approximation: the two were computed
# together in the same frame at the same instant.
#
# Written because "the vehicle went 2646 km sideways" and "the plan told it to"
# are different statements and the recordings could not tell them apart.
import csv, json, math, os, sys

src = sys.argv[1]
out = sys.argv[2] if len(sys.argv) > 2 else 'againstplan.html'
title = sys.argv[3] if len(sys.argv) > 3 else 'Flown against planned'

rows = [r for r in csv.DictReader(open(src, newline='')) if r.get('phase')]

def col(k, d=0.0):
    out = []
    for r in rows:
        v = r.get(k)
        if v is None or v == '' or 'nan' in v:
            out.append(d)
        else:
            try:
                out.append(float(v))
            except ValueError:
                out.append(d)
    return out

t = col('t'); alt = col('altitude'); spd = col('speed'); rng = col('range_km')
cross = col('cross_km'); drag = col('drag'); dref = col('d_ref'); href = col('href')
lat = col('lat_deg'); lon = col('lon_deg'); bank = col('bank_deg'); az = col('az_err_deg')
ptg = col('plan_to_go'); pdh = col('plan_dh'); pdv = col('plan_dv'); pdc = col('plan_dcross')
phase = [r['phase'] for r in rows]

# The plan itself, by subtraction. Height above the runway is what plan_dh is
# measured from, so the planned height needs the same datum.
elev = col('elev')
hagl = col('h_agl')
planned_h = [hagl[i] - pdh[i] if ptg[i] != 0.0 else None for i in range(len(rows))]
planned_v = [spd[i] - pdv[i] if ptg[i] != 0.0 else None for i in range(len(rows))]
planned_c = [cross[i] * 1000.0 - pdc[i] if ptg[i] != 0.0 else None for i in range(len(rows))]

step = max(1, len(rows) // 2500)
idx = [i for i in range(0, len(rows), step)]

def series(*names):
    src_map = {'t': t, 'alt': alt, 'spd': spd, 'rng': rng, 'cross': cross,
               'drag': drag, 'dref': dref, 'href': href, 'hagl': hagl,
               'bank': bank, 'az': az, 'ptg': ptg,
               'ph': planned_h, 'pv': planned_v, 'pc': planned_c}
    out = {}
    for n in names:
        vals = []
        for i in idx:
            v = src_map[n][i]
            vals.append(None if v is None else round(v, 3))
        out[n] = vals
    return out

marks = []
for i in range(1, len(rows)):
    if phase[i] != phase[i - 1]:
        marks.append({'t': t[i], 'name': phase[i], 'rng': rng[i], 'alt': alt[i],
                      'cross': cross[i], 'spd': spd[i]})

data = {
    'title': title,
    's': series('t', 'alt', 'spd', 'rng', 'cross', 'drag', 'dref', 'href',
                'hagl', 'bank', 'az', 'ptg', 'ph', 'pv', 'pc'),
    'phase': [phase[i] for i in idx],
    'marks': marks,
}

tmpl = open(os.path.join(os.path.dirname(__file__), 'againstplan.tmpl.html'),
            encoding='utf-8').read()
open(out, 'w', encoding='utf-8').write(tmpl.replace('__DATA__', json.dumps(data)))
print('wrote %s, %d samples of %d' % (os.path.abspath(out), len(idx), len(rows)))

have = [i for i in range(len(rows)) if ptg[i] != 0.0]
if have:
    worst = max(have, key=lambda i: abs(pdc[i]))
    print('worst crossrange gap %.0f km at t=%.0f s: flown %.0f km, planned %.0f km'
          % (pdc[worst] / 1000.0, t[worst], cross[worst], planned_c[worst] / 1000.0))
    worst = max(have, key=lambda i: abs(pdh[i]))
    print('worst height gap     %.0f m  at t=%.0f s: flown %.0f m, planned %.0f m'
          % (pdh[worst], t[worst], hagl[worst], planned_h[worst]))
