# The last part of a flight drawn in the runway's own frame, with the runway
# drawn to scale. Mercator is useless at this size: a kilometre and a half of
# ground track is a thousandth of a degree, and the thing that matters - whether
# the vehicle is between the edges - is invisible on it.
import csv, json, math, os, sys

src = sys.argv[1]
out = sys.argv[2] if len(sys.argv) > 2 else 'runway.html'
title = sys.argv[3] if len(sys.argv) > 3 else 'Runway frame'
seconds = float(sys.argv[4]) if len(sys.argv) > 4 else 60.0

rows = [r for r in csv.DictReader(open(src, newline='')) if r.get('phase')]
def col(k, d=0.0):
    return [float(r[k]) if r.get(k) not in (None, '', '-nan(ind)') else d for r in rows]

t = col('t'); vx = col('veh_x'); vy = col('veh_y'); h = col('h_agl')
spd = col('speed'); bank = col('bank_deg'); aoa = col('aoa_deg')
az = col('az_err_deg'); g = col('load_g')
phase = [r['phase'] for r in rows]
leg = [r.get('leg', '') for r in rows]

# The window: the last N seconds of motion, not of the recording. A vehicle that
# has stopped is still being sampled and would fill the whole window with one
# point.
stop = len(rows) - 1
for i, v in enumerate(spd):
    if v < 0.5 and t[i] > t[0] + 1.0:
        stop = i
        break
keep = [i for i in range(len(rows)) if t[stop] - seconds <= t[i] <= t[stop] + 2.0]

touchdown = None
for i in keep:
    if phase[i] in ('ROLLOUT', 'COMPLETE') or h[i] < 1.0:
        touchdown = i
        break

data = {
  'title': title,
  'x': [round(vx[i], 1) for i in keep],
  'y': [round(vy[i], 1) for i in keep],
  'h': [round(h[i], 2) for i in keep],
  't': [round(t[i], 2) for i in keep],
  'spd': [round(spd[i], 1) for i in keep],
  'bank': [round(bank[i], 1) for i in keep],
  'az': [round(az[i], 1) for i in keep],
  'phase': [phase[i] for i in keep],
  'leg': [leg[i] for i in keep],
  # Runway 33 at the Shuttle Landing Facility, from Orbiter's own base file:
  # 5131 m long and 100 m wide, so the edge is 50 m from the centreline.
  'runway': {'length': 5131.0, 'width': 100.0},
  'touchdown': None if touchdown is None else {
      'x': vx[touchdown], 'y': vy[touchdown], 'h': h[touchdown],
      'spd': spd[touchdown], 't': t[touchdown]},
  'rest': {'x': vx[stop], 'y': vy[stop], 't': t[stop]},
  'span': round(t[stop] - t[keep[0]], 1),
}

tmpl = open(os.path.join(os.path.dirname(__file__), 'runwayview.tmpl.html'),
            encoding='utf-8').read()
open(out, 'w', encoding='utf-8').write(tmpl.replace('__DATA__', json.dumps(data)))
print('wrote %s, %d samples over %.1f s' % (os.path.abspath(out), len(keep), data['span']))
if touchdown is not None:
    print('touchdown %+.0f m along, %+.0f m off, %.1f m/s'
          % (vx[touchdown], vy[touchdown], spd[touchdown]))
print('at rest   %+.0f m along, %+.0f m off; the runway edge is at +/-50 m'
      % (vx[stop], vy[stop]))
