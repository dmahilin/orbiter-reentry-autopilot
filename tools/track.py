# The ground track of a recorded flight, in Mercator, with the phase boundaries
# marked. Nothing else: this answers "where did it go", and only that.
import csv, json, math, os, sys

src = sys.argv[1]
out = sys.argv[2] if len(sys.argv) > 2 else 'track.html'
title = sys.argv[3] if len(sys.argv) > 3 else 'Ground track'

rows = [r for r in csv.DictReader(open(src, newline='')) if r.get('phase')]
def col(k, d=0.0):
    return [float(r[k]) if r.get(k) not in (None, '') else d for r in rows]

t = col('t'); lat = col('lat_deg'); lon = col('lon_deg')
alt = col('altitude'); spd = col('speed'); rng = col('range_km')
phase = [r['phase'] for r in rows]
leg = [r.get('leg', '') for r in rows]

# Mercator. Latitude is clamped short of the poles, which this flight never
# approaches, and the projection is the whole point of the request: a straight
# line on it is a constant heading.
def merc(la):
    la = max(-85.0, min(85.0, la))
    return math.degrees(math.log(math.tan(math.radians(45.0 + la / 2.0))))

# Longitude unwrapped, so a track crossing the date line stays one line.
lonu = [lon[0]]
for i in range(1, len(lon)):
    d = lon[i] - lon[i - 1]
    while d > 180.0:
        d -= 360.0
    while d < -180.0:
        d += 360.0
    lonu.append(lonu[-1] + d)

# Where the runway is. The recorder carries the range to it but not its
# position, so it is recovered by trilateration from three widely separated
# samples: three ranges from three known points fix a point on a sphere. That
# is exact rather than a lookup, so it works for any target the flight was
# aimed at without a site table.
def great_circle(la1, lo1, la2, lo2, R=6371000.0):
    p1, p2 = math.radians(la1), math.radians(la2)
    dl = math.radians(lo2 - lo1)
    a = math.sin((p2-p1)/2)**2 + math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    return 2*R*math.asin(min(1.0, math.sqrt(a)))

def find_runway():
    picks = [0, len(rows)//2, len(rows)-1]
    if len(rows) < 3:
        return None
    best, bestcost = None, 1e30
    # Coarse then fine, because a closed form needs care with the branch and a
    # search over a sphere this small is cheap and cannot pick the wrong root.
    la0, lo0, dla, dlo = lat[-1], lon[-1], 40.0, 40.0
    for _ in range(60):
        step_la, step_lo = dla/8.0, dlo/8.0
        for i in range(-8, 9):
            for j in range(-8, 9):
                la = la0 + i*step_la
                lo = lo0 + j*step_lo
                if abs(la) > 89.0:
                    continue
                cost = 0.0
                for k in picks:
                    d = great_circle(lat[k], lon[k], la, lo)/1000.0
                    cost += (d - rng[k])**2
                if cost < bestcost:
                    bestcost, best = cost, (la, lo)
        la0, lo0 = best
        dla, dlo = dla/3.0, dlo/3.0
        if dla < 1e-6:
            break
    return {'lat': best[0], 'lon': best[1], 'rms': math.sqrt(bestcost/len(picks))}

runway = find_runway()

marks = []
for i in range(1, len(rows)):
    if phase[i] != phase[i - 1]:
        marks.append({'t': t[i], 'name': phase[i], 'lon': lonu[i], 'lat': lat[i],
                      'alt': alt[i], 'spd': spd[i], 'rng': rng[i]})

step = max(1, len(rows) // 3000)
idx = list(range(0, len(rows), step))
if idx[-1] != len(rows) - 1:
    idx.append(len(rows) - 1)

data = {
  'title': title,
  'lon': [round(lonu[i], 4) for i in idx],
  'lat': [round(lat[i], 4) for i in idx],
  'alt': [round(alt[i], 0) for i in idx],
  't': [round(t[i], 1) for i in idx],
  'phase': [phase[i] for i in idx],
  'marks': marks,
  'runway': runway,
  'alt_all': [round(alt[i], 0) for i in idx],
  'rng_all': [round(rng[i], 2) for i in idx],
  'start': {'lon': lonu[0], 'lat': lat[0], 'alt': alt[0], 'rng': rng[0]},
  'end': {'lon': lonu[-1], 'lat': lat[-1], 'alt': alt[-1], 'rng': rng[-1]},
}

tmpl = open(os.path.join(os.path.dirname(__file__), 'track.tmpl.html'),
            encoding='utf-8').read()
open(out, 'w', encoding='utf-8').write(tmpl.replace('__DATA__', json.dumps(data)))
print('wrote %s (%d KB), %d points' % (os.path.abspath(out),
                                       os.path.getsize(out) // 1024, len(idx)))
print('longitude %.2f to %.2f, latitude %.2f to %.2f, %d phase changes'
      % (min(lonu), max(lonu), min(lat), max(lat), len(marks)))
if runway:
    print('runway fixed at %.4f, %.4f by trilateration, residual %.2f km'
          % (runway['lat'], runway['lon'], runway['rms']))
