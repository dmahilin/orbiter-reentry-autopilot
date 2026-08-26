"""Integrate the energy corridor backwards from the runway and find where a
flight leaves it.

The forward reference profile has a degree of freedom the runway does not: it is
rescaled every cycle to fit whatever range is left, so a vehicle carrying energy
it cannot lose is described by a reference that has already been stretched to
accommodate the surplus. The error hides inside the reference. Integrating
backwards from touchdown removes that freedom, because the runway is a fixed
point and there is nothing to rescale.

This is the construction TM-104744 draws as its ES and EMEP boundary lines, the
limits of wings level dive and of range stretch. We did not have it.

  dE/ds = D / g          E = h + V^2 / 2g, s measured backwards from touchdown

so the upper boundary is the curve traced by always dissipating as hard as the
vehicle is allowed to, and the lower boundary by always dissipating as little as
it can while still holding a glide. A flight above the upper boundary can no
longer reach the runway, and the point where it crossed is where the energy
stopped being spent.

  python tools/energy_corridor.py <profile.cfg> [track.csv] [--top 50000]
"""

import bisect
import csv
import io
import math
import sys


def load_profile(path):
    scalars = {}
    aero = []
    section = None
    for line in io.open(path, encoding="utf-8"):
        text = line.strip()
        if text.startswith("["):
            section = text
            continue
        if not text or text.startswith("#"):
            continue
        if section == "[aero]":
            parts = text.split()
            if len(parts) == 4:
                aero.append(tuple(float(p) for p in parts))
        elif "=" in text:
            key, value = text.split("=", 1)
            scalars[key.strip()] = value.strip()
    return scalars, aero


class Aero(object):
    """Bilinear interpolation over the same table the guidance reads."""

    def __init__(self, rows):
        self.mach = sorted({r[0] for r in rows})
        self.aoa = sorted({r[1] for r in rows})
        self.table = {(r[0], r[1]): (r[2], r[3]) for r in rows}

    def at(self, mach, aoa):
        mach = min(max(mach, self.mach[0]), self.mach[-1])
        aoa = min(max(aoa, self.aoa[0]), self.aoa[-1])
        i = max(1, bisect.bisect_left(self.mach, mach))
        j = max(1, bisect.bisect_left(self.aoa, aoa))
        m0, m1 = self.mach[i - 1], self.mach[i]
        a0, a1 = self.aoa[j - 1], self.aoa[j]
        fm = 0.0 if m1 == m0 else (mach - m0) / (m1 - m0)
        fa = 0.0 if a1 == a0 else (aoa - a0) / (a1 - a0)
        out = []
        for k in (0, 1):
            v00 = self.table[(m0, a0)][k]
            v10 = self.table[(m1, a0)][k]
            v01 = self.table[(m0, a1)][k]
            v11 = self.table[(m1, a1)][k]
            out.append((1 - fm) * ((1 - fa) * v00 + fa * v01) +
                       fm * ((1 - fa) * v10 + fa * v11))
        return out


G = 9.81
RHO0 = 1.225
SCALE_H = 8500.0
SOUND = 340.0


class Vehicle(object):
    def __init__(self, scalars, aero):
        self.aero = Aero(aero)
        self.area = float(scalars["reference_area"])
        self.brake_area = float(scalars["speedbrake_drag_area"])
        self.n_max = float(scalars["max_load_factor"])
        self.q_max = float(scalars["max_dynamic_pressure"])
        self.entry_aoa = float(scalars["entry_aoa_deg"])
        self.taem_aoa = float(scalars["taem_aoa_deg"])
        self.touchdown = float(scalars["touchdown_speed"])
        self.approach = float(scalars["approach_speed"])
        self.mass = 15470.0

    def drag_accel(self, speed, altitude, aoa, brake):
        """Drag deceleration at a stated attitude and speedbrake setting."""
        mach = speed / SOUND
        cl, cd = self.aero.at(mach, aoa)
        if brake:
            cd += self.brake_area / self.area
        density = RHO0 * math.exp(-max(altitude, 0.0) / SCALE_H)
        q = 0.5 * density * speed * speed
        return q * self.area * cd / self.mass, cl, cd, q

    def load_limited(self, speed, aoa):
        """Largest drag the load factor allows at this attitude."""
        cl, cd = self.aero.at(speed / SOUND, aoa)
        ld = cl / cd if cd > 0.0 else 0.0
        return self.n_max * G / math.sqrt(1.0 + ld * ld)


def solve_altitude(vehicle, energy, aoa, brake, hardest):
    """Split an energy height into altitude and speed.

    Descending buys density and therefore drag, until the load factor limit
    stops it. The hardest-dissipating trajectory sits exactly on that limit, so
    the altitude is the one where the achievable drag equals the allowed drag.
    The gentlest one flies as high as it can while still holding the glide.
    """
    lo, hi = 0.0, max(energy - 1.0, 1.0)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        speed = math.sqrt(max(2.0 * G * (energy - mid), 1.0))
        achievable, _, _, q = vehicle.drag_accel(speed, mid, aoa, brake)
        allowed = vehicle.load_limited(speed, aoa)
        if q > vehicle.q_max:
            lo = mid
            continue
        if hardest:
            # Too high: the air cannot supply the allowed drag, so come down.
            if achievable < allowed:
                hi = mid
            else:
                lo = mid
        else:
            if achievable > allowed:
                lo = mid
            else:
                hi = mid
    altitude = 0.5 * (lo + hi)
    speed = math.sqrt(max(2.0 * G * (energy - altitude), 1.0))
    return altitude, speed


def best_drag_aoa(vehicle, speed, altitude, brake):
    """Attitude that dissipates hardest here, within the load factor limit."""
    best = (0.0, vehicle.taem_aoa)
    for step in range(0, 61, 1):
        aoa = float(step)
        achievable, _, _, _ = vehicle.drag_accel(speed, altitude, aoa, brake)
        allowed = vehicle.load_limited(speed, aoa)
        drag = min(achievable, allowed)
        if drag > best[0]:
            best = (drag, aoa)
    return best[1]


def best_glide_aoa(vehicle, speed):
    """Attitude of best lift to drag, which is the least dissipation available."""
    best = (0.0, vehicle.taem_aoa)
    mach = speed / SOUND
    for step in range(1, 31):
        aoa = float(step)
        cl, cd = vehicle.aero.at(mach, aoa)
        if cd <= 0.0:
            continue
        if cl / cd > best[0]:
            best = (cl / cd, aoa)
    return best[1]


def steepest_sustainable(vehicle, speed, altitude):
    """Path gradient the vehicle can actually hold, brake out.

    dE/ds = D/g, and for a glider holding a steady path that is just the
    tangent of the flight path angle: everything the drag takes out comes from
    height. This is the honest ceiling on dissipation. The load factor limit is
    not: two and a half g of drag would need a dive no approach ever flies, so a
    boundary drawn from it permits energy the vehicle can never get rid of.
    """
    mach = speed / SOUND
    best = 0.0
    for step in range(0, 31):
        aoa = float(step)
        cl, cd = vehicle.aero.at(mach, aoa)
        cd += vehicle.brake_area / vehicle.area
        if cl <= 0.0:
            continue
        best = max(best, cd / cl)
    return best


def boundary(vehicle, to_range, step=250.0):
    """Integrate dE/ds backwards from touchdown along the steepest path.

    Returns (range from touchdown, energy height, altitude, speed, gradient).
    """
    energy = vehicle.touchdown * vehicle.touchdown / (2.0 * G)
    out = [(0.0, energy, 0.0, vehicle.touchdown, 0.0)]
    s = 0.0
    altitude = 0.0
    speed = vehicle.touchdown
    while s < to_range:
        # On the steep segment the vehicle holds its approach speed and spends
        # the energy as height, which is what an unpowered approach does.
        speed = vehicle.approach
        altitude = max(energy - speed * speed / (2.0 * G), 0.0)
        gradient = steepest_sustainable(vehicle, speed, altitude)
        energy += gradient * step
        s += step
        out.append((s, energy, altitude, speed, gradient))
    return out


def read_flight(path, top):
    rows = []
    for row in csv.DictReader(io.open(path, encoding="utf-8")):
        altitude = float(row["altitude"])
        if altitude > top:
            continue
        speed = float(row["speed"])
        rows.append((float(row["range_km"]) * 1000.0,
                     altitude + speed * speed / (2.0 * G),
                     altitude, speed, row["phase"], row["leg"]))
    return rows


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    scalars, aero = load_profile(sys.argv[1])
    vehicle = Vehicle(scalars, aero)

    track = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith("--") else None
    top = 50000.0
    if "--top" in sys.argv:
        top = float(sys.argv[sys.argv.index("--top") + 1])

    limit = boundary(vehicle, 400000.0)
    gradient = limit[1][4]
    print("Energy allowed against range still to fly, integrated backwards from")
    print("touchdown at %.0f m/s along the steepest path the vehicle can hold with"
          % vehicle.touchdown)
    print("the speedbrake out: %.4f of energy height per metre of range, which is a"
          % gradient)
    print("%.2f degree path. Anything above this line cannot be got rid of."
          % math.degrees(math.atan(gradient)))
    print()

    if not track:
        for want in (0.0, 20000.0, 50000.0, 100000.0, 200000.0):
            row = min(limit, key=lambda r: abs(r[0] - want))
            print("  %6.0f km to go: at most %6.1f km of energy height" %
                  (want / 1000.0, row[1] / 1000.0))
        return

    flight = read_flight(track, top)
    if not flight:
        print("no flight samples below %.0f km" % (top / 1000.0))
        return

    allowed = lambda s: min(limit, key=lambda r: abs(r[0] - s))[1]
    print("%8s %9s %8s %11s %11s %10s  %s" %
          ("range km", "alt km", "speed", "E flown km", "E max km", "excess km", "leg"))
    for i in range(0, len(flight), max(1, len(flight) // 22)):
        s, energy, altitude, speed, phase, leg = flight[i]
        print("%8.1f %9.1f %8.0f %11.1f %11.1f %10.1f  %s" %
              (s / 1000.0, altitude / 1000.0, speed, energy / 1000.0,
               allowed(s) / 1000.0, (energy - allowed(s)) / 1000.0, leg))

    print()
    inside = [f for f in flight if f[1] <= allowed(f[0])]
    print("Samples inside the corridor: %d of %d." % (len(inside), len(flight)))
    turn = [f for f in flight if f[5] == "HAC TURN"]
    if turn:
        f = turn[0]
        need = f[1] - vehicle.touchdown * vehicle.touchdown / (2.0 * G)
        print()
        print("At the start of the alignment turn: %.1f km to go, %.1f km altitude, %.0f m/s."
              % (f[0] / 1000.0, f[2] / 1000.0, f[3]))
        print("  energy to shed  : %.2f km" % (need / 1000.0))
        print("  range available : %.2f km" % (f[0] / 1000.0))
        print("  gradient needed : %.4f  (%.2f deg)"
              % (need / f[0], math.degrees(math.atan(need / f[0]))))
        print("  gradient flyable: %.4f  (%.2f deg)"
              % (gradient, math.degrees(math.atan(gradient))))
        ratio = (need / f[0]) / gradient
        print("  the turn needs %.2f times the descent the vehicle can hold." % ratio)


if __name__ == "__main__":
    main()
