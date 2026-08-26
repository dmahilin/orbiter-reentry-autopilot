"""Draw the descent from harness telemetry: a plan view and an axonometric one.

Reads the CSV that harness/deorb_entrysim writes and emits two SVG fragments,
each one line of viewBox followed by the body, for the document in doc/ to
embed. Keeping it here rather than reconstructing it by hand each time is the
only way the picture stays honest about what the code currently does: every
number in it comes from the run or from the terminal geometry the run printed.

  python tools/draw_approach.py <track.csv> <outdir> [--vex 3.4] [--top 50000]

The camera for the axonometric view looks along the runway rather than across
it. Turning it is a real change of information, not decoration: across the
runway the alignment cones overlap each other and the final approach is
foreshortened into nothing.
"""

import csv
import io
import math
import os
import sys

DEG = math.pi / 180.0
EARTH_R = 6371000.0

# Shuttle Landing Facility, from Orbiter's own Config/Earth/Base/Canaveral.cfg.
RWY_LAT = 28.6156 * DEG
RWY_LON = -80.6944 * DEG
RWY_HDG = 330.1 * DEG   # landing direction of runway 33
RWY_LEN = 5131.0
RWY_WIDTH = 100.0

# How much wider than life the runway may be drawn. A hundred metres is a hair
# at a two hundred kilometre frame, so it has to be exaggerated to be seen at
# all; drawing it twenty times over made it look as though the alignment cone
# ran into the threshold, when the cone in fact stops four kilometres short.
RWY_DRAW_WIDTH = 900.0

# Alignment geometry. Defaults are what TaemTerminal derives for the DeltaGlider
# and the harness prints at the top of every run; override with --hac when the
# derivation changes, so the drawing cannot quietly show a circle the code no
# longer flies.
HAC_R = 4899.0
HAC_R1 = 0.0684 * HAC_R
FINAL_D = 2.0 * HAC_R


def local_xy(lat, lon):
    """Metres north and east of the runway threshold, flat enough at this size."""
    north = (lat - RWY_LAT) * EARTH_R
    east = (lon - RWY_LON) * EARTH_R * math.cos(RWY_LAT)
    return north, east


def runway_frame(north, east):
    """x along the landing direction, y to the right of it."""
    x = north * math.cos(RWY_HDG) + east * math.sin(RWY_HDG)
    y = -north * math.sin(RWY_HDG) + east * math.cos(RWY_HDG)
    return x, y


def cone_points(end_sign, side, steps=140):
    """The spiral one alignment cone is flown on, in the runway frame.

    end_sign is +1 for runway 33 and -1 for its reciprocal; side is +1 for a
    cone to the right of the landing direction.
    """
    pts = []
    for i in range(steps + 1):
        psi = 2.0 * math.pi * i / steps
        r = HAC_R + HAC_R1 * psi
        cx, cy = -FINAL_D, side * HAC_R
        # Rollout sits at radial -pi/2 for a right hand cone, and flying forward
        # increases the radial. psi is the turn still to fly, so walking psi up
        # walks backwards around the spiral, away from rollout.
        ang = -side * (0.5 * math.pi + psi)
        px = cx + r * math.cos(ang)
        py = cy + r * math.sin(ang)
        if end_sign < 0:
            # The other threshold is at the far end of the runway and its
            # landing direction is reversed, so this is a half turn about the
            # runway centre rather than about the origin.
            px, py = RWY_LEN - px, -py
        pts.append((px, py))
    return pts


def load_track(path, top):
    track = []
    with io.open(path, encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            alt = float(row["altitude"])
            if alt > top:
                continue
            north, east = local_xy(float(row["lat_deg"]) * DEG, float(row["lon_deg"]) * DEG)
            x, y = runway_frame(north, east)
            track.append((x, y, alt, row["phase"], row["leg"]))
    return track


def path_d(points, project):
    parts = []
    for i, p in enumerate(points):
        px, py = project(p)
        parts.append("%s%.0f %.0f" % ("M" if i == 0 else "L", px, py))
    return "".join(parts)


def segments(track):
    """Split the track wherever the leg changes, so each leg can be styled."""
    out = []
    current = None
    for point in track:
        key = point[4] if point[3] not in ("PREENTRY", "TEMP CTRL", "EQ GLIDE",
                                           "CONST DRAG", "TRANSITION") else "ENTRY"
        if current is None or current[0] != key:
            if current is not None:
                out.append(current)
                current = (key, [out[-1][1][-1], point])
            else:
                current = (key, [point])
        else:
            current[1].append(point)
    if current is not None:
        out.append(current)
    return out


LEG_CLASS = {
    "ENTRY": "trk trk-e",
    "S-TURN": "trk trk-s",
    "ACQUIRE": "trk trk-a",
    "HAC TURN": "trk trk-h",
    "PREFINAL": "trk trk-p",
    "FLARE": "trk trk-p",
    "ROLLOUT": "trk trk-p",
    "STOPPED": "trk trk-p",
}


def runway_shape(project):
    """The runway as a closed rectangle, not as a fat line.

    A stroked line has to carry the width in its stroke, and a stroke wide
    enough to be seen at this scale is twenty times the real runway. Drawing the
    outline instead keeps the exaggeration in one place and visible.
    """
    half = 0.5 * RWY_DRAW_WIDTH
    corners = [(0.0, -half, 0.0), (RWY_LEN, -half, 0.0),
               (RWY_LEN, half, 0.0), (0.0, half, 0.0)]
    pts = [project(c) for c in corners]
    d = "".join("%s%.0f %.0f" % ("M" if i == 0 else "L", p[0], p[1])
                for i, p in enumerate(pts)) + "Z"
    return '<path class="rwy" d="%s"/>' % d


def bounds(pairs, pad=0.06):
    xs = [p[0] for p in pairs]
    ys = [p[1] for p in pairs]
    x0, x1 = min(xs), max(xs)
    y0, y1 = min(ys), max(ys)
    w, h = x1 - x0, y1 - y0
    span = max(w, h)
    return x0 - pad * span, y0 - pad * span, w + 2 * pad * span, h + 2 * pad * span


def write(outdir, name, viewbox, body):
    path = os.path.join(outdir, name)
    io.open(path, "w", encoding="utf-8", newline="\n").write(
        "%.0f %.0f %.0f %.0f\n%s" % (viewbox[0], viewbox[1], viewbox[2], viewbox[3], body))
    return path


def draw_plan(track, outdir):
    # Screen axes: x to the right is the runway's y, y down is minus the
    # runway's x, so the landing direction points up the page.
    def project(p):
        return (p[1], -p[0])

    parts = []
    for side in (1, -1):
        for end in (1, -1):
            pts = [(px, py, 0.0) for px, py in cone_points(end, side)]
            selected = end > 0 and side < 0
            parts.append('<path class="cone%s" d="%s"/>'
                         % (" cone-sel" if selected else "", path_d(pts, project)))

    rx0, ry0 = project((0.0, 0.0, 0.0))
    rx1, ry1 = project((RWY_LEN, 0.0, 0.0))
    parts.append(runway_shape(project))

    for leg, points in segments(track):
        parts.append('<path class="%s" d="%s"/>'
                     % (LEG_CLASS.get(leg, "trk trk-a"), path_d(points, project)))

    projected = [project(p) for p in track]
    projected += [(rx0, ry0), (rx1, ry1)]
    for side in (1, -1):
        for end in (1, -1):
            projected += [project((px, py, 0.0)) for px, py in cone_points(end, side, 40)]
    return write(outdir, "frag2d.svg", bounds(projected), "".join(parts))


def draw_axo(track, outdir, vex):
    # Axonometric, looking ALONG the runway. The scene is turned a quarter turn
    # from the across-the-runway view: what was x is now y.
    c, s = math.cos(28.0 * DEG), math.sin(28.0 * DEG)

    def project(p):
        x, y, z = p[0], p[1], p[2]
        return ((y + x) * c, (y - x) * s - z * vex)

    def ground(p):
        return project((p[0], p[1], 0.0))

    parts = []

    # Ground grid, so the vertical exaggeration has something to be read against.
    step = 25000.0
    xs = [p[0] for p in track] + [0.0, RWY_LEN]
    ys = [p[1] for p in track] + [0.0]
    gx0 = math.floor(min(xs) / step) * step
    gx1 = math.ceil(max(xs) / step) * step
    gy0 = math.floor(min(ys) / step) * step
    gy1 = math.ceil(max(ys) / step) * step
    grid = []
    gxn = int(round((gx1 - gx0) / step))
    gyn = int(round((gy1 - gy0) / step))
    for i in range(gxn + 1):
        a = ground((gx0 + i * step, gy0, 0.0))
        b = ground((gx0 + i * step, gy1, 0.0))
        grid.append('<line x1="%.0f" y1="%.0f" x2="%.0f" y2="%.0f"/>' % (a[0], a[1], b[0], b[1]))
    for j in range(gyn + 1):
        a = ground((gx0, gy0 + j * step, 0.0))
        b = ground((gx1, gy0 + j * step, 0.0))
        grid.append('<line x1="%.0f" y1="%.0f" x2="%.0f" y2="%.0f"/>' % (a[0], a[1], b[0], b[1]))
    parts.append('<g class="grid3">%s</g>' % "".join(grid))

    # Shadow first, then the drop lines, then the cones, then the track, so the
    # reading order on the page is the reading order in depth.
    parts.append('<path class="shadow" d="%s"/>' % path_d(track, ground))

    drops = []
    for i in range(0, len(track), 45):
        top = project(track[i])
        bot = ground(track[i])
        drops.append('<line x1="%.0f" y1="%.0f" x2="%.0f" y2="%.0f"/>'
                     % (top[0], top[1], bot[0], bot[1]))
    parts.append('<g class="drop">%s</g>' % "".join(drops))

    for side in (1, -1):
        for end in (1, -1):
            pts = [(px, py, 0.0) for px, py in cone_points(end, side)]
            selected = end > 0 and side < 0
            parts.append('<path class="cone%s" d="%s"/>'
                         % (" cone-sel" if selected else "", path_d(pts, project)))

    parts.append(runway_shape(ground))

    for leg, points in segments(track):
        parts.append('<path class="%s" d="%s"/>'
                     % (LEG_CLASS.get(leg, "trk trk-a"), path_d(points, project)))

    projected = [project(p) for p in track] + [ground(p) for p in track]
    projected += [(float(v) for v in (0, 0))]
    projected = [tuple(p) for p in projected]
    for i in range(gxn + 1):
        projected.append(ground((gx0 + i * step, gy0, 0.0)))
        projected.append(ground((gx0 + i * step, gy1, 0.0)))
    for j in range(gyn + 1):
        projected.append(ground((gx0, gy0 + j * step, 0.0)))
        projected.append(ground((gx1, gy0 + j * step, 0.0)))
    return write(outdir, "frag3d.svg", bounds(projected), "".join(parts))


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    csv_path, outdir = sys.argv[1], sys.argv[2]
    vex = 3.4
    top = 50000.0
    args = sys.argv[3:]
    for i, a in enumerate(args):
        if a == "--vex":
            vex = float(args[i + 1])
        elif a == "--top":
            top = float(args[i + 1])
        elif a == "--hac":
            global HAC_R, HAC_R1, FINAL_D
            HAC_R = float(args[i + 1])
            HAC_R1 = 0.0684 * HAC_R
            FINAL_D = 2.0 * HAC_R

    track = load_track(csv_path, top)
    if len(track) < 2:
        sys.exit("no track below %.0f m in %s" % (top, csv_path))

    p2 = draw_plan(track, outdir)
    p3 = draw_axo(track, outdir, vex)

    xs = [p[0] for p in track]
    ys = [p[1] for p in track]
    print("%d points below %.0f km" % (len(track), top / 1000.0))
    print("along the runway %.0f to %.0f km, across %.0f to %.0f km"
          % (min(xs) / 1000.0, max(xs) / 1000.0, min(ys) / 1000.0, max(ys) / 1000.0))
    print("wrote %s and %s" % (p2, p3))


if __name__ == "__main__":
    main()
