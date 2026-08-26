"""Build the RPOS and RVEL a scenario needs, by the documented transform.

Orbiter states a vessel's orbiting position and velocity in the ECLIPTIC frame:
OrbiterAPI.h says so on the VESSELSTATUS fields in as many words, "position
relative to rbody in ecliptic frame". Everything else in this project works in
the planet's own rotating frame, so a scenario written by hand needs the
transform between them, and getting it wrong produces an orbit of exactly the
right size and period in exactly the wrong plane.

The transform is documented, not derived here. OrbiterAPI.h gives it on
oapiGetPlanetObliquityMatrix and oapiGetPlanetCurrentRotation:

    Ra = Ry(theta) . Rx(phi)          obliquity, time independent
    R  = Ra . Ry(omega)               planet local -> ecliptic

with theta the longitude of the ascending node of the equator, phi the
obliquity, and omega the planet's current rotation angle. The Technical
Reference gives the same thing as equation 97. Orbiter's frame is left handed
and its ecliptic north pole is (0,1,0), which is why the pole here is the y axis
and not the z axis it would be in most textbooks.

The three angles come from the planet's own configuration file, so this works
for any planet in the installation rather than only for Earth.

  python tools/scenario_state.py --planet Earth --mjd 51981.6008401528 \\
      --circular 200000 --over 28.6156 -80.6944 --lead 0.55
"""

import io
import math
import os
import sys

TWO_PI = 2.0 * math.pi
DEG = math.pi / 180.0


def read_planet(orbiter_root, planet):
    """The rotation constants Orbiter itself uses, from its own configuration."""
    path = os.path.join(orbiter_root, "Config", planet + ".cfg")
    values = {}
    for line in io.open(path, encoding="utf-8", errors="replace"):
        line = line.split(";")[0]
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        try:
            values[key.strip()] = float(value.strip())
        except ValueError:
            pass
    return values


# The two matrices exactly as OrbiterAPI.h writes them on
# oapiGetPlanetObliquityMatrix and oapiGetPlanetCurrentRotation. Transcribed
# rather than reasoned about: the y rotation was previously written with the
# opposite sense, which is the transpose, and a transpose here is not a sign
# error that shows up as an obvious tilt. It moved the vessel 2*omega in
# longitude while leaving the latitude exact, so the state looked correct in
# every way except the one that mattered.
#
#   Rx(a) = [ 1  0       0     ]      Ry(a) = [ cos a  0  -sin a ]
#           [ 0  cos a  -sin a ]              [   0    1     0   ]
#           [ 0  sin a   cos a ]              [ sin a  0   cos a ]


def rot_x(v, a):
    c, s = math.cos(a), math.sin(a)
    return (v[0], c * v[1] - s * v[2], s * v[1] + c * v[2])


def rot_y(v, a):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] - s * v[2], v[1], s * v[0] + c * v[2])


def local_to_ecliptic(v, theta, phi, omega):
    """R = Ry(theta) . Rx(phi) . Ry(omega), applied to a planet-local vector."""
    return rot_y(rot_x(rot_y(v, omega), phi), theta)


def from_lat_lon(lat, lon, radius):
    """Planet-local Cartesian, pole on y, longitude measured from +x towards +z."""
    return (radius * math.cos(lat) * math.cos(lon),
            radius * math.sin(lat),
            radius * math.cos(lat) * math.sin(lon))


def unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def rotate_about(v, axis, angle):
    """Rodrigues, for walking a point back along a great circle."""
    k = unit(axis)
    c, s = math.cos(angle), math.sin(angle)
    kd = sum(k[i] * v[i] for i in range(3))
    kx = cross(k, v)
    return tuple(v[i] * c + kx[i] * s + k[i] * kd * (1.0 - c) for i in range(3))


def arot_for(ground, rhat, aoa, theta, phi, omega):
    """AROT for a vehicle flying `ground` with wings level at `aoa` [rad].

    A scenario without this line starts the vehicle at the identity attitude in
    the ecliptic frame, which over Florida is roughly nose down and half rolled
    over. The autopilot then spends its first seconds recovering from an
    attitude no flight would ever have been in, and everything after that starts
    from the wrong place.

    The composition is the one OrbiterAPI.h states for VESSELSTATUS2::arot:

        R = Rx(alpha) Ry(beta) Rz(gamma),   r_global = R r_local

    with Rx, Ry, Rz exactly as written there. The columns of R are the images of
    the vessel's own axes, and Orbiter's vessel frame is x right, y up, z
    forward, so the three columns are the right wing, the vessel's up and the
    nose. Scenario files carry the angles in degrees, not the radians the header
    documents for the struct: shipped scenarios contain values past a hundred.
    """
    f = unit(ground)

    # Local vertical with the along-track part removed, so pitching about it
    # changes the angle of attack and nothing else.
    dot_rf = sum(rhat[i] * f[i] for i in range(3))
    u0 = unit(tuple(rhat[i] - f[i] * dot_rf for i in range(3)))

    nose = tuple(f[i] * math.cos(aoa) + u0[i] * math.sin(aoa) for i in range(3))
    up = tuple(-f[i] * math.sin(aoa) + u0[i] * math.cos(aoa) for i in range(3))

    # Right wing from the other two rather than from a handedness argument. The
    # determinant of the three columns has to be plus one, and right = up cross
    # nose is the choice that gives it: for the identity attitude, nose is z and
    # up is y, and y cross z is x.
    right = cross(up, nose)

    cols = [local_to_ecliptic(right, theta, phi, omega),
            local_to_ecliptic(up, theta, phi, omega),
            local_to_ecliptic(nose, theta, phi, omega)]
    r = [[cols[c][row] for c in range(3)] for row in range(3)]

    # Inverting the composition above term by term: R[0][2] is -sin(beta),
    # R[1][2] and R[2][2] are sin(alpha)cos(beta) and cos(alpha)cos(beta), and
    # R[0][0] and R[0][1] are cos(beta)cos(gamma) and cos(beta)sin(gamma).
    beta = math.asin(max(-1.0, min(1.0, -r[0][2])))
    alpha = math.atan2(r[1][2], r[2][2])
    gamma = math.atan2(r[0][1], r[0][0])
    return (math.degrees(alpha), math.degrees(beta), math.degrees(gamma))


def main():
    args = sys.argv[1:]

    def opt(name, default=None, count=1):
        if name not in args:
            return default
        at = args.index(name)
        got = args[at + 1:at + 1 + count]
        return [float(g) for g in got] if count > 1 else got[0]

    root = opt("--orbiter", r"C:\Orbiter2024")
    planet = opt("--planet", "Earth")
    mjd = float(opt("--mjd", "51981.6008401528"))
    altitude = float(opt("--circular", "200000"))
    over = opt("--over", None, 2)
    lead = float(opt("--lead", "0.55"))
    incl = float(opt("--inclination", "0")) * DEG
    entry_time = float(opt("--entry-time", "0"))
    entry_range = float(opt("--entry-range", "0"))

    cfg = read_planet(root, planet)
    radius = cfg["Size"]
    mu = cfg.get("Mass", 5.97237e24) * 6.67430e-11
    if "GM" in cfg:
        mu = cfg["GM"]

    theta = cfg.get("LAN", 0.0)
    phi = cfg.get("Obliquity", 0.0)
    period_rot = cfg.get("SidRotPeriod", 86164.0)
    offset = cfg.get("SidRotOffset", 0.0)
    lan_mjd = cfg.get("LAN_MJD", 51544.5)

    # The planet's rotation angle at this date, which is the omega of the
    # documented composition. Written out rather than taken from an API because
    # a scenario is built before there is a simulation to ask.
    elapsed = (mjd - lan_mjd) * 86400.0
    omega = offset + TWO_PI * (elapsed % period_rot) / period_rot

    r = radius + altitude
    speed = math.sqrt(mu / r)
    period = TWO_PI * math.sqrt(r ** 3 / mu)

    # Direct mode: a flight state stated in the planet's own frame, converted to
    # the ecliptic position and velocity a scenario carries. Used to build an
    # entry-only scenario from the state the deorbit solver says the burn will
    # actually produce, so the two scenarios cannot end up describing different
    # flights and sending two debugging sessions in different directions.
    at = opt("--at", None, 6)
    aoa = float(opt("--aoa", "0"))
    if at is not None:
        lat, lon = at[0] * DEG, at[1] * DEG
        r = radius + at[2]
        gs, fpa, hdg = at[3], at[4] * DEG, at[5] * DEG

        p_local = from_lat_lon(lat, lon, r)
        rhat = unit(p_local)
        east = unit(cross(rhat, (0.0, 1.0, 0.0)))
        north = cross(east, rhat)
        ground = tuple(rhat[i] * (gs * math.sin(fpa)) +
                       north[i] * (gs * math.cos(fpa) * math.cos(hdg)) +
                       east[i] * (gs * math.cos(fpa) * math.sin(hdg)) for i in range(3))
        carried = cross((0.0, -TWO_PI / period_rot, 0.0), p_local)
        v_local = tuple(ground[i] + carried[i] for i in range(3))

        print("state at lat %.4f lon %.4f alt %.0f m, ground %.1f m/s, fpa %.3f, heading %.3f"
              % (at[0], at[1], at[2], gs, at[4], at[5]))
        print()
        print("  RPOS %.1f %.1f %.1f" % local_to_ecliptic(p_local, theta, phi, omega))
        print("  RVEL %.3f %.3f %.3f" % local_to_ecliptic(v_local, theta, phi, omega))
        print("  AROT %.3f %.3f %.3f"
              % arot_for(ground, rhat, aoa * DEG, theta, phi, omega))
        return

    if over is None:
        sys.exit("--over <lat> <lon> is required")
    tlat, tlon = over[0] * DEG, over[1] * DEG

    # An orbit cannot reach a latitude above its inclination, and one that only
    # just reaches it crosses at right angles to the parallel. A margin above
    # the target latitude gives a ground track that runs across the target at a
    # usable angle instead of over the top of it.
    if incl <= 0.0:
        incl = abs(tlat) + 8.0 * DEG

    # The plane is aimed at the runway AS IT WILL BE WHEN THE VEHICLE CROSSES
    # THE ENTRY INTERFACE, and the vehicle is placed exactly the range the entry
    # guidance wants to fly short of it.
    #
    # Aiming at the orbital pass instead is what broke the last scenario. The
    # vehicle leaves the orbit at the interface, nine hundred seconds before it
    # would have passed over the runway had it stayed up, and in nine hundred
    # seconds the planet turns the runway three and a half degrees east. That is
    # three hundred and fifty kilometres of crossrange the entry never asked for,
    # against a budget of two hundred, and every one of a hundred and eighty
    # ignition points was refused for it.
    #
    # Both numbers come from the solver rather than from a guess: run the probe,
    # read the interface time and the range it wants, put them here.
    coast = entry_time if entry_time > 0.0 else lead * period
    target = from_lat_lon(tlat, tlon + TWO_PI * coast / period_rot, r)

    # The vehicle covers its own arc in that time and then stops short by the
    # range the entry has to fly.
    arc = TWO_PI * coast / period + entry_range / radius

    # The plane is fixed by its inclination, not searched for.
    #
    # Every plane through the target is reachable, and the previous version
    # scanned them and scored only the START latitude, which says nothing about
    # the inclination: it settled on a nearly polar orbit that passed over the
    # runway on a ground track running due north. The vehicle then had to fly
    # off six thousand kilometres of crossrange it has no way to fly off.
    #
    # A plane's inclination is the angle between its normal and the pole, so
    # writing the normal down directly is one equation. n is perpendicular to
    # the target, so it lies on the great circle spanned by e1 and e2 below,
    # and the pole component picks the point on it.
    that = unit(target)
    e1 = unit(cross(that, (0.0, 1.0, 0.0)))
    e2 = cross(that, e1)
    if abs(math.cos(incl)) > abs(e2[1]):
        sys.exit("inclination %.1f deg cannot reach latitude %.1f deg"
                 % (math.degrees(incl), math.degrees(tlat)))

    # Two roots for the ascending and the descending pass, and each normal may
    # be taken either way round, which is the direction of travel. Prograde is
    # the one whose longitude increases along the motion.
    best = None
    for root in (0, 1):
        psi = math.asin(math.cos(incl) / e2[1])
        if root:
            psi = math.pi - psi
        for sense in (1.0, -1.0):
            axis = tuple(sense * (math.cos(psi) * e1[i] + math.sin(psi) * e2[i])
                         for i in range(3))
            start = rotate_about(target, axis, -arc)
            ahead = rotate_about(target, axis, -arc + 0.01)
            east = (math.atan2(ahead[2], ahead[0]) -
                    math.atan2(start[2], start[0]) + math.pi) % TWO_PI - math.pi
            if east <= 0.0:
                continue
            # Among the prograde options prefer the one starting nearest the
            # target's own latitude band, so the coast does not spend itself
            # crossing latitudes it will only have to cross back.
            score = abs(abs(math.asin(start[1] / r)) - abs(tlat))
            if best is None or score < best[0]:
                best = (score, start, axis)
    if best is None:
        sys.exit("no prograde plane found")
    _, start, axis = best

    # Circular: rotating the start forward about the plane normal is what
    # carries it to the target, so the velocity is the derivative of exactly
    # that rotation, and start and velocity cannot disagree about the plane.
    velocity = tuple(c * speed for c in unit(cross(axis, start)))

    p = local_to_ecliptic(start, theta, phi, omega)
    v = local_to_ecliptic(velocity, theta, phi, omega)

    lat = math.degrees(math.asin(start[1] / r))
    lon = math.degrees(math.atan2(start[2], start[0]))
    print("planet %s: radius %.0f m, obliquity %.6f rad, rotation %.6f rad at MJD %.6f"
          % (planet, radius, phi, omega, mjd))
    print("circular orbit %.0f km, speed %.1f m/s, period %.0f s"
          % (altitude / 1000.0, speed, period))
    print("inclination %.2f deg" % math.degrees(incl))
    print("interface at %.0f s, %.0f km short of the runway" % (coast, entry_range / 1000.0))
    print("start over lat %.3f lon %.3f" % (lat, lon))
    print()
    print("  RPOS %.1f %.1f %.1f" % p)
    print("  RVEL %.3f %.3f %.3f" % v)

    # Local mean time at the target, which is what "land in daylight" actually
    # means and needs no celestial geometry at all: the local meridian runs
    # ahead of Greenwich by its longitude, fifteen degrees to the hour.
    utc = (mjd - math.floor(mjd)) * 24.0
    local = (utc + over[1] / 15.0) % 24.0
    print()
    print("  local mean time at the target: %02d:%02d"
          % (int(local), int((local - int(local)) * 60.0)))

    # The same state in the terms the solver takes, so the geometry can be
    # checked against the real acceptance window without starting a simulator.
    # The pole is y here, following Orbiter's ecliptic frame, so the horizon
    # triad is built for that and not for the z-pole one core/nav uses. Only the
    # basis differs; latitude, speed, flight path and heading do not.
    rhat = unit(start)
    east = unit(cross(rhat, (0.0, 1.0, 0.0)))
    north = cross(east, rhat)
    # The planet's angular velocity in THIS frame is minus y, not plus.
    #
    # Longitude runs from +x towards +z here, and the documented Ry carries a
    # planet-fixed point towards increasing ecliptic longitude as omega grows,
    # so the surface moves east. Solving Omega cross r for a surface velocity
    # due east at longitude zero gives Omega = (0, -omega, 0). Taken as plus y
    # it comes out as adding the surface motion instead of removing it, and the
    # ground speed reads eight thousand where it should read seven and a half.
    carried = cross((0.0, -TWO_PI / period_rot, 0.0), start)
    ground = tuple(velocity[i] - carried[i] for i in range(3))
    gs = math.sqrt(sum(c * c for c in ground))
    fpa = math.degrees(math.asin(sum(ground[i] * rhat[i] for i in range(3)) / gs))
    hdg = math.degrees(math.atan2(sum(ground[i] * east[i] for i in range(3)),
                                  sum(ground[i] * north[i] for i in range(3))))
    print()
    print("  probe --state %.4f %.4f %.0f %.1f %.4f %.4f --target %.4f %.4f"
          % (lat, lon, altitude, gs, fpa, hdg % 360.0, over[0], over[1]))


if __name__ == "__main__":
    main()
