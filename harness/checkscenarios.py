"""Where each shipped scenario actually starts, without launching anything.

Written because a scenario's description is not evidence. "Touchdown trial,
twenty metres out" says the vehicle begins twenty metres short of the threshold
on the extended centreline; measured, it begins 617 metres PAST the threshold
and 372 metres off the centreline, and it reaches the ground 1.4 seconds later.
Both facts were available offline and neither was checked before the scenario
was flown, scored and drawn.

The rule this enforces is the project owner's: nothing that begins closer than
30 km from the threshold is a test. Not because such a state is invalid, but
because the autopilot is a stack of loops with integrators, and a run that ends
before they have settled measures the transient after engagement rather than the
control.

    python harness/checkscenarios.py
"""
import glob
import io
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))

import scenario_state as ss  # noqa: E402

ORBITER = "C:/Orbiter2024"
SCENARIOS = os.path.join(ROOT, "scenarios", "DeorbMFD")
MINIMUM_RANGE_KM = 30.0


def ecliptic_to_local(v, theta, phi, omega):
    """The inverse of scenario_state.local_to_ecliptic, by reversing the three
    rotations in the opposite order. Same matrices, same angles, no new
    convention introduced."""
    return ss.rot_y(ss.rot_x(ss.rot_y(v, -theta), -phi), -omega)


def lat_lon_of(v):
    x, y, z = v
    r = math.sqrt(x * x + y * y + z * z)
    if r <= 0.0:
        return 0.0, 0.0, 0.0
    lat = math.asin(max(-1.0, min(1.0, y / r)))
    lon = math.atan2(z, x)
    return math.degrees(lat), math.degrees(lon), r


def great_circle(la1, lo1, la2, lo2, radius):
    p1, p2 = math.radians(la1), math.radians(la2)
    dl = math.radians(lo2 - lo1)
    a = (math.sin((p2 - p1) / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2)
    return 2 * radius * math.asin(min(1.0, math.sqrt(a)))


def runway_ends(base_cfg, base_lat, base_lon, radius):
    """Every runway end in a base file, as latitude and longitude.

    north = -x, east = +z, up = +y. Established in Runway.h against four known
    objects at Canaveral and reproducing the real runways 33 and 31; not
    re-derived here, because a second derivation is a second chance to get it
    wrong.
    """
    text = io.open(base_cfg, encoding="utf-8", errors="replace").read()
    ends = []
    for block in re.finditer(r"^RUNWAY\s*$(.*?)(?=^\s*\w+\s*$|\Z)", text,
                             re.M | re.S):
        body = block.group(1)
        pts = []
        for key in ("END1", "END2"):
            m = re.search(r"^\s*%s\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)" % key,
                          body, re.M)
            if m:
                x, _, z = (float(m.group(i)) for i in (1, 2, 3))
                north, east = -x, z
                d = math.hypot(north, east)
                brg = math.atan2(east, north)
                la, lo = ss_destination(base_lat, base_lon, brg, d, radius)
                pts.append((la, lo))
        if len(pts) == 2:
            ends.append(pts)
    return ends


def ss_destination(lat, lon, bearing, distance, radius):
    lat, lon = math.radians(lat), math.radians(lon)
    dr = distance / radius
    la = math.asin(math.sin(lat) * math.cos(dr)
                   + math.cos(lat) * math.sin(dr) * math.cos(bearing))
    lo = lon + math.atan2(math.sin(bearing) * math.sin(dr) * math.cos(lat),
                          math.cos(dr) - math.sin(lat) * math.sin(la))
    return math.degrees(la), math.degrees(lo)


def base_for(target):
    name = "Habana" if "habana" in target.lower() else "Canaveral"
    path = os.path.join(ORBITER, "Config", "Earth", "Base", name + ".cfg")
    text = io.open(path, encoding="utf-8", errors="replace").read()
    m = re.search(r"^\s*Location\s*=\s*([-+\d.]+)\s+([-+\d.]+)", text, re.M)
    return path, float(m.group(2)), float(m.group(1))


def main():
    planet = ss.read_planet(ORBITER, "Earth")
    theta = float(planet.get("LAN", 0.0))
    phi = float(planet.get("Obliquity", 0.0))
    radius = float(planet.get("Size", 6371010.0))
    rot_offset = float(planet.get("SidRotOffset", 0.0))
    rot_period = float(planet.get("SidRotPeriod", 86164.0))

    print("%-58s %9s %9s %10s  %s"
          % ("scenario", "alt km", "range km", "speed m/s", "verdict"))
    print("-" * 104)

    ok, rejected = [], []
    for path in sorted(glob.glob(os.path.join(SCENARIOS, "*.scn"))):
        name = os.path.splitext(os.path.basename(path))[0]
        text = io.open(path, encoding="utf-8", errors="replace").read()

        target = "Cape Canaveral"
        m = re.search(r"^\s*TARGET\s+(.+?)\s*$", text, re.M)
        if m and "GL-01" not in m.group(1):
            target = m.group(1)

        mjd = 0.0
        mm = re.search(r"^\s*Date\s+MJD\s+([\d.]+)", text, re.M)
        if mm:
            mjd = float(mm.group(1))

        rp = re.search(r"^\s*RPOS\s+([-\d.eE]+)\s+([-\d.eE]+)\s+([-\d.eE]+)", text, re.M)
        rv = re.search(r"^\s*RVEL\s+([-\d.eE]+)\s+([-\d.eE]+)\s+([-\d.eE]+)", text, re.M)
        if not rp:
            print("%-58s %9s %9s %10s  no RPOS, not an orbiting start"
                  % (name[:58], "-", "-", "-"))
            continue

        pos = tuple(float(rp.group(i)) for i in (1, 2, 3))
        speed = 0.0
        if rv:
            vel = tuple(float(rv.group(i)) for i in (1, 2, 3))
            speed = math.sqrt(sum(c * c for c in vel))

        omega = 2.0 * math.pi * ((mjd - 51544.5) * 86400.0 / rot_period) + rot_offset
        local = ecliptic_to_local(pos, theta, phi, omega)
        lat, lon, r = lat_lon_of(local)
        alt = r - radius

        base_cfg, blat, blon = base_for(target)
        ends = runway_ends(base_cfg, blat, blon, radius)
        best = min((great_circle(lat, lon, e[0], e[1], radius)
                    for pair in ends for e in pair), default=float("inf"))

        verdict = "ok"
        if best / 1000.0 < MINIMUM_RANGE_KM:
            verdict = "REJECTED, starts inside %g km" % MINIMUM_RANGE_KM
            rejected.append(name)
        else:
            ok.append(name)
        print("%-58s %9.1f %9.1f %10.0f  %s"
              % (name[:58], alt / 1000.0, best / 1000.0, speed, verdict))

    print()
    print("%d scenarios may be flown, %d are rejected" % (len(ok), len(rejected)))
    for name in rejected:
        print("   rejected: %s" % name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
