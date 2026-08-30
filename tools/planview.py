# The planned trajectory on its own, from deorb_plan's JSON.
#
# Not a flight and not a comparison: this is what the autopilot intends to do
# before anything is flown. It exists because the plan had no positions at all
# until now - it stated a range, a height, a speed and a lateral offset, and
# nothing that answered "where should the vehicle be" - so there was nothing for
# four separate control channels to hold in common.
import json, math, os, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXE = os.path.join(ROOT, 'build', 'vs2026', 'harness', 'Release', 'deorb_plan.exe')
PROFILE = os.path.join(ROOT, 'config', 'vehicles', 'DeltaGlider.cfg')

out = sys.argv[1] if len(sys.argv) > 1 else 'plan.html'
args = sys.argv[2:] if len(sys.argv) > 2 else [
    '--speed', '7550', '--alt', '93000', '--range', '8200',
    '--cross', '0', '--end', '0', '--side', '-1']

raw = subprocess.run([EXE, PROFILE] + args, capture_output=True, text=True, cwd=ROOT)
if raw.returncode != 0:
    print(raw.stderr)
    sys.exit(raw.returncode)
plan = json.loads(raw.stdout)

# The entry samples carry range and crossrange but no position, so they are
# placed the same way the boundaries are: back along the approach bearing by the
# range still to fly, then across it by the offset. Same construction, same
# assumption, stated once in Planner.cpp.
RE = 6371000.0
bounds = plan['boundaries']
threshold = None
for b in bounds:
    if b['name'] == 'TOUCHDOWN':
        threshold = b
if threshold is None:
    threshold = bounds[-1]
approach = math.radians(threshold['hdg'])
back = approach + math.pi


def destination(lat, lon, bearing, distance):
    la, lo = math.radians(lat), math.radians(lon)
    dr = distance / RE
    la2 = math.asin(math.sin(la) * math.cos(dr)
                    + math.cos(la) * math.sin(dr) * math.cos(bearing))
    lo2 = lo + math.atan2(math.sin(bearing) * math.sin(dr) * math.cos(la),
                          math.cos(dr) - math.sin(la) * math.sin(la2))
    return math.degrees(la2), math.degrees(lo2)


# The threshold itself, from the touchdown boundary and its own range.
th_lat, th_lon = destination(threshold['lat'], threshold['lon'], approach,
                             threshold['range'])

track = []
for s in plan.get('entry', []):
    la, lo = destination(th_lat, th_lon, back, s['r'])
    if abs(s['y']) > 1.0:
        la, lo = destination(la, lo, back + math.pi / 2, s['y'])
    track.append({'lat': round(la, 4), 'lon': round(lo, 4),
                  'h': round(s['h'], 0), 'r': round(s['r'] / 1000.0, 1),
                  'v': round(s['v'], 0), 'sign': s['sign'],
                  'y': round(s['y'] / 1000.0, 1)})

data = {
    'title': 'The planned trajectory',
    'runway': {'name': plan['runway']['name'] or 'runway',
               'designator': plan['runway']['designator'],
               'lat': round(th_lat, 5), 'lon': round(th_lon, 5),
               'hdg': round(math.degrees(approach), 1)},
    'boundaries': bounds,
    'track': track,
    'reversals': plan.get('reversals', []),
    'closed': plan['closed'],
    'state': plan['state'],
}

tmpl = open(os.path.join(os.path.dirname(__file__), 'planview.tmpl.html'),
            encoding='utf-8').read()
open(out, 'w', encoding='utf-8').write(tmpl.replace('__DATA__', json.dumps(data)))
print('wrote %s' % os.path.abspath(out))
print('threshold at %.5f, %.5f, approach heading %.1f deg'
      % (th_lat, th_lon, math.degrees(approach)))
print('%d boundaries, %d entry samples, reversals at %s m/s'
      % (len(bounds), len(track), ', '.join('%.0f' % v for v in data['reversals'])))
