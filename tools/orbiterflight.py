# Renders a recording made inside Orbiter, for flights that did not reach the
# runway and where the Habana approach page therefore draws nothing meaningful.
#
# The panels are chosen for the question "what went wrong", not "how close did
# it land": ground track against the target, the vertical profile, and the two
# channels the 3-DOF model cannot represent at all - the angle of attack the
# vehicle actually held against the one it was told to hold, and the load that
# came of the difference.
import csv, json, math, os, sys

src = sys.argv[1]
out = sys.argv[2] if len(sys.argv) > 2 else 'flight.html'
title = sys.argv[3] if len(sys.argv) > 3 else 'Orbiter flight'

rows = [r for r in csv.DictReader(open(src, newline='')) if r.get('phase')]
def col(k, d=0.0):
    return [float(r[k]) if r.get(k) not in (None, '') else d for r in rows]

t = col('t'); alt = col('altitude'); spd = col('speed'); rng = col('range_km')
lat = col('lat_deg'); lon = col('lon_deg'); g = col('load_g'); q = col('dynp')
aoa = col('aoa_deg'); aoac = col('aoa_cmd'); bank = col('bank_deg')
bankc = col('bank_cmd'); mach = col('mach'); cross = col('cross_km')
phase = [r['phase'] for r in rows]

# Where the runway is, recovered from the vehicle's own range and bearing at the
# first sample rather than from a site table, so this works for any target.
tgt_lat = tgt_lon = None
if rows and rows[0].get('az_err_deg') is not None:
    pass  # the recorder carries no target position; fall back to the last approach

# The touchdown point and the point of closest approach say where it ended up.
closest = min(range(len(rows)), key=lambda i: rng[i])

step = max(1, len(rows) // 2400)
idx = list(range(0, len(rows), step))
def series(*keys):
    src_map = {'t': t, 'alt': alt, 'spd': spd, 'rng': rng, 'lat': lat, 'lon': lon,
               'g': g, 'q': q, 'aoa': aoa, 'aoac': aoac, 'bank': bank,
               'bankc': bankc, 'mach': mach, 'cross': cross}
    return {k: [round(src_map[k][i], 3) for i in idx] for k in keys}

peak = max(range(len(rows)), key=lambda i: g[i])
data = {
  'title': title,
  's': series('t', 'alt', 'spd', 'rng', 'lat', 'lon', 'g', 'q', 'aoa', 'aoac',
              'bank', 'bankc', 'mach', 'cross'),
  'phases': [phase[i] for i in idx],
  'peak': {'t': t[peak], 'g': g[peak], 'alt': alt[peak], 'aoa': aoa[peak],
           'q': q[peak], 'spd': spd[peak]},
  'closest': {'t': t[closest], 'rng': rng[closest], 'alt': alt[closest]},
  'end': {'t': t[-1], 'rng': rng[-1], 'lat': lat[-1], 'lon': lon[-1]},
  'start': {'lat': lat[0], 'lon': lon[0], 'alt': alt[0], 'rng': rng[0]},
}

tmpl = open(os.path.join(os.path.dirname(__file__), 'orbiterflight.tmpl.html'),
            encoding='utf-8').read()
open(out, 'w', encoding='utf-8').write(tmpl.replace('__DATA__', json.dumps(data)))
print('wrote %s (%d KB), %d samples of %d'
      % (os.path.abspath(out), os.path.getsize(out) // 1024, len(idx), len(rows)))
print('peak load %.1f g at t=%.0f, aoa %.0f deg, %.0f Pa, alt %.0f m'
      % (g[peak], t[peak], aoa[peak], q[peak], alt[peak]))
print('closest approach %.1f km at t=%.0f; ended %.1f km out'
      % (rng[closest], t[closest], rng[-1]))
