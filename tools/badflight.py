# Renders one recorded flight as a standalone page: what the guidance planned
# against what the vehicle actually flew.
#
# The plan is not stored in the recording, so it is reconstructed here from the
# same geometry the vehicle used - the straight leg to the alignment cone, the
# spiral around it, and the final straight - anchored at the state the terminal
# phase was handed. That is the path the vehicle was supposed to fly from the
# moment it took over, and drawing it beside the real one is the only way to see
# where the two parted company.
#
# Written for the step-9 failure case: an S-turn eleven kilometres from the
# runway, touchdown 18.6 km along and 9.9 km off the centreline.
import csv, json, math, os, sys

src = sys.argv[1] if len(sys.argv) > 1 else 'scratchpad/bad.csv'
out = sys.argv[2] if len(sys.argv) > 2 else 'scratchpad/badflight.html'

rows = list(csv.DictReader(open(src, newline='')))
def col(k, d=0.0):
    return [float(r[k]) if r.get(k) not in (None, '') else d for r in rows]

t = col('t'); alt = col('altitude'); hagl = col('h_agl'); href = col('href')
vx = col('veh_x'); vy = col('veh_y'); rng = col('range_km')
eerr = col('e_err'); sb = col('speedbrake'); bank = col('bank_deg')
lat = col('lat_deg'); lon = col('lon_deg'); spd = col('speed')
pred = col('predicted'); dref = col('d_ref'); drefa = col('d_ref_alt')
leg = [r.get('leg', '') for r in rows]

# Geometry. Taken from the recording where it is there - the Orbiter recorder
# carries hac_r - so the page is not pinned to one landing site.
recorded = [v for v in col('hac_r') if v > 100.0] if 'hac_r' in rows[0] else []
HAC_R = sorted(recorded)[len(recorded)//2] if recorded else 6049.2
FINAL = 2.0 * HAC_R + 2000.0
SLOPE = math.tan(math.radians(20.0))

# Path along the trajectory, great circle, for the vertical profile.
RE = 6371000.0
path = [0.0]
for i in range(1, len(rows)):
    p1, p2 = math.radians(lat[i-1]), math.radians(lat[i])
    dl = math.radians(lon[i] - lon[i-1])
    a = math.sin((p2-p1)/2)**2 + math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    path.append(path[-1] + 2*RE*math.asin(min(1.0, math.sqrt(a))))
total = path[-1]
togo = [(total - p)/1000.0 for p in path]

term = [i for i in range(len(rows)) if vx[i] != 0.0 or vy[i] != 0.0]
t0 = term[0] if term else 0

# Which side the cone sits on, from where the vehicle actually circled it.
hac = [i for i in term if leg[i] == 'HAC TURN']
side = -1 if (hac and sum(vy[i] for i in hac) < 0) else 1

# The aim point of the steep line, recovered from the code's own output rather
# than re-derived: href = (predicted - steepAim) * tan(20 deg) on the steep line.
aims = [pred[i] - href[i]/SLOPE for i in term if pred[i] > 20000.0]
steep_aim = sorted(aims)[len(aims)//2] if aims else 2000.0

# ---- the planned ground track, from the handover state -----------------------
# Straight to the tangency point, spiral around the cone, straight down final.
cx, cy = -FINAL, side * HAC_R
px, py = vx[t0], vy[t0]
d = math.hypot(px - cx, py - cy)
plan_xy = [(px, py)]
if d > HAC_R:
    alpha = math.acos(HAC_R / d)
    th_p = math.atan2(py - cy, px - cx)
    th_t = th_p + (alpha if side > 0 else -alpha)
    tx, ty = cx + HAC_R*math.cos(th_t), cy + HAC_R*math.sin(th_t)
    plan_xy.append((tx, ty))
    th_r = math.atan2(-cy, 0.0)
    sweep = ((th_r - th_t) if side > 0 else (th_t - th_r)) % (2*math.pi)
    n = max(2, int(math.degrees(sweep)/2))
    for k in range(1, n+1):
        a = th_t + (sweep*k/n)*(1 if side > 0 else -1)
        plan_xy.append((cx + HAC_R*math.cos(a), cy + HAC_R*math.sin(a)))
plan_xy.append((-FINAL, 0.0))
plan_xy.append((0.0, 0.0))

# Range still to fly at each planned point, walked backwards from the threshold,
# and the reference height that goes with it. This is the plan in both planes.
plan = []
acc = 0.0
for i in range(len(plan_xy)-1, -1, -1):
    if i < len(plan_xy)-1:
        acc += math.hypot(plan_xy[i+1][0]-plan_xy[i][0], plan_xy[i+1][1]-plan_xy[i][1])
    plan.append({'x': round(plan_xy[i][0], 1), 'y': round(plan_xy[i][1], 1),
                 'r': round(acc, 1), 'h': round(max((acc - steep_aim)*SLOPE, 0.0), 1)})
plan.reverse()

marks = []
for i in range(1, len(rows)):
    if leg[i] != leg[i-1] and i >= t0:
        marks.append({'t': t[i], 'leg': leg[i], 'x': vx[i], 'y': vy[i], 'h': hagl[i],
                      'r': rng[i], 'e': eerr[i], 'href': href[i], 'sb': sb[i]})

SRC = {'t': t, 'x': vx, 'y': vy, 'h': hagl, 'href': href, 'rng': rng, 'e': eerr,
       'sb': sb, 'bank': bank, 'lat': lat, 'lon': lon, 'alt': alt, 'togo': togo,
       'spd': spd, 'pred': pred, 'dref': dref, 'drefa': drefa}
def series(idx, *keys):
    return {k: [round(SRC[k][i], 2) for i in idx] for k in keys}

tidx = list(range(t0, len(rows)))
high = [i for i in range(0, len(rows), 3) if alt[i] < 100000.0]

data = {
  'term': series(tidx, 't', 'x', 'y', 'h', 'href', 'rng', 'e', 'sb', 'pred'),
  'legs': [leg[i] for i in tidx],
  'desc': series(high, 'togo', 'alt', 'drefa', 'spd'),
  'plan': plan,
  'marks': marks,
  'hac': {'r': HAC_R, 'final': FINAL, 'side': side, 'aim': round(steep_aim, 1)},
  'handover': {'t': t[t0], 'x': vx[t0], 'y': vy[t0], 'h': hagl[t0],
               'href': href[t0], 'r': rng[t0], 'e': eerr[t0]},
  'touchdown': {'x': vx[-1], 'y': vy[-1], 'h': hagl[-1], 'spd': spd[-1]},
}

tmpl = open(os.path.join(os.path.dirname(__file__), 'badflight.tmpl.html'),
            encoding='utf-8').read()
open(out, 'w', encoding='utf-8').write(tmpl.replace('__DATA__', json.dumps(data)))
print('wrote %s (%d KB)' % (os.path.abspath(out), os.path.getsize(out)//1024))
print('cone side %+d, steep aim %.0f m, plan has %d points, plan range %.1f km'
      % (side, steep_aim, len(plan), plan[0]['r']/1000.0))
