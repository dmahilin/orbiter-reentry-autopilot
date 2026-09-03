"""Draw one flight the way a pilot would ask about it, not the way the code is written.

Four panels, all from one recording:

  1. the approach in the RUNWAY's frame - the flown track, the alignment circle
     the terminal phase was actually holding, the threshold and the strip to
     scale, so "did it fly the cone" is a picture and not an inference;
  2. the lateral offset from the extended centreline against distance to the
     threshold, which is the one number that says whether anything was trying
     to remove it;
  3. the stretch nobody can read - from the attitude release down to the
     terminal handover - with the bank commanded against the bank flown, the
     attitude commanded against the attitude flown, and what the vertical
     channel was asking for;
  4. the vertical profile against the reference the guidance was holding.

    python tools/flightlook.py <recording.csv> --base Habana --out look.html

The runway comes from Orbiter's own base file, parsed here with the frame
convention the module's own parser documents: north = -x, east = +z, up = +y.
"""
import argparse
import csv
import io
import json
import math
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def read_runways(base_path):
    """EVERY RUNWAY block of an Orbiter base file, in latitude and longitude.

    All of them, because a base can have more than one - Canaveral has two -
    and taking the first drew the wrong strip.
    """
    text = io.open(base_path, encoding="utf-8", errors="replace").read()
    loc = re.search(r"^Location\s*=\s*([-+\d.]+)\s+([-+\d.]+)", text, re.M)
    if not loc:
        raise SystemExit("no Location line in %s" % base_path)
    lon0, lat0 = float(loc.group(1)), float(loc.group(2))

    R = 6371010.0
    runways = []
    for block in re.finditer(r"^RUNWAY\b(.*?)^END\b", text, re.M | re.S):
        body = block.group(1)
        ends = re.findall(r"END([12])\s+([-+\d.]+)\s+([-+\d.]+)\s+([-+\d.]+)", body)
        if len(ends) < 2:
            continue
        width = 50.0
        w = re.search(r"WIDTH\s+([\d.]+)", body)
        if w:
            width = float(w.group(1))
        out = []
        for _, x, _y, z in ends[:2]:
            north = -float(x)
            east = float(z)
            out.append((lat0 + math.degrees(north / R),
                        lon0 + math.degrees(east / (R * math.cos(math.radians(lat0))))))
        runways.append({"ends": out, "width": width, "lat0": lat0, "lon0": lon0})
    if not runways:
        raise SystemExit("no RUNWAY block in %s" % base_path)
    return runways


def destination(lat, lon, brg, dist, R=6371010.0):
    """Degrees in, degrees out."""
    p1, l1 = math.radians(lat), math.radians(lon)
    d = dist / R
    p2 = math.asin(math.sin(p1) * math.cos(d) + math.cos(p1) * math.sin(d) * math.cos(brg))
    l2 = l1 + math.atan2(math.sin(brg) * math.sin(d) * math.cos(p1),
                         math.cos(d) - math.sin(p1) * math.sin(p2))
    return math.degrees(p2), math.degrees(l2)


def bearing(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return math.atan2(y, x)


def great_circle(lat1, lon1, lat2, lon2, R=6371010.0):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    a = (math.sin((p2 - p1) / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2)
    return 2 * R * math.asin(math.sqrt(min(1.0, a)))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("csv")
    p.add_argument("--base", default="C:/Orbiter2024/Config/Earth/Base/Habana.cfg")
    p.add_argument("--end", type=int, default=None,
                   help="which threshold to measure against; default is whichever "
                        "the flight actually used, read from rwy_end")
    p.add_argument("--runway", type=int, default=None,
                   help="index of the RUNWAY block, when the plan cannot be matched")
    p.add_argument("--out", default=os.path.join(ROOT, "flightlook.html"))
    p.add_argument("--open", action="store_true")
    args = p.parse_args()

    runways = read_runways(args.base)
    rw = runways[0]
    rows = [r for r in csv.DictReader(io.open(args.csv, encoding="utf-8", errors="replace"))
            if r.get("phase")]
    if not rows:
        raise SystemExit("no samples with a phase in %s" % args.csv)

    def f(r, k, d=0.0):
        try:
            return float(r[k])
        except (KeyError, TypeError, ValueError):
            return d

    end = args.end
    if end is None:
        used = {int(f(r, "rwy_end", -1)) for r in rows if r.get("leg")}
        used.discard(-1)
        end = sorted(used)[0] if used else 0

    thr = rw["ends"][end]
    other = rw["ends"][1 - end]
    landing = bearing(thr[0], thr[1], other[0], other[1])

    # THE FRAME COMES FROM THE PLAN, NOT FROM THIS FILE'S ARITHMETIC.
    #
    # veh_x and veh_y are written by the module in the frame of the runway it
    # is actually planning to: x along the landing direction from the
    # threshold, y to its right. Recomputing that here from a base file meant
    # guessing which runway, and a base with two of them - Canaveral has two -
    # made the guess wrong: on 2026-09-02 the flown track ended fifteen
    # kilometres from the drawn strip while the recording had the vehicle on
    # the centreline. Take the plan's own numbers, and the two can never
    # disagree again. The base file is then used for one thing only: the shape
    # of the strip, and the runway chosen from it is the one whose threshold
    # sits where the plan's origin sits.
    usePlanFrame = any(r.get("veh_x") not in (None, "") for r in rows)
    if usePlanFrame:
        anchor = next((r for r in reversed(rows)
                       if (f(r, "lat_deg") != 0.0 or f(r, "lon_deg") != 0.0)
                       and (f(r, "veh_x") != 0.0 or f(r, "veh_y") != 0.0)), None)
        if anchor is not None:
            # Walk back from a sample to where the plan puts the threshold.
            ax, ay = f(anchor, "veh_x"), f(anchor, "veh_y")
            alat, alon = f(anchor, "lat_deg"), f(anchor, "lon_deg")
            best, bestD = rw, None
            for cand in runways:
                for e in (0, 1):
                    t = cand["ends"][e]
                    o = cand["ends"][1 - e]
                    land = bearing(t[0], t[1], o[0], o[1])
                    plat, plon = destination(t[0], t[1], land, ax)
                    plat, plon = destination(plat, plon, land + math.pi / 2, ay)
                    d = great_circle(plat, plon, alat, alon)
                    if bestD is None or d < bestD:
                        best, bestD, bestEnd = cand, d, e
            if bestD is not None and bestD < 3000.0:
                rw, end = best, bestEnd
                thr = rw["ends"][end]
                other = rw["ends"][1 - end]
                landing = bearing(thr[0], thr[1], other[0], other[1])
                print("runway taken from the plan: end %d, threshold matched to %.0f m"
                      % (end, bestD))
            else:
                usePlanFrame = False
                print("no base runway matches the plan's frame; falling back to "
                      "this tool's own geometry")
        else:
            usePlanFrame = False

    track = []
    for r in rows:
        lat, lon = f(r, "lat_deg"), f(r, "lon_deg")
        if lat == 0.0 and lon == 0.0:
            continue
        # THE TRACK IS THE COORDINATES, ALWAYS - the whole flight has them,
        # while veh_x/veh_y exist only once the route does. Those columns are
        # used for one thing, above: to identify WHICH runway the approach was
        # flown to. Getting that from the plan and the path from the recorded
        # position is the combination that is right everywhere.
        rng = great_circle(thr[0], thr[1], lat, lon)
        brg = bearing(thr[0], thr[1], lat, lon)
        rel = brg - landing
        fx, fy = rng * math.cos(rel), rng * math.sin(rel)
        # Path flown along the track, zero at the threshold and negative
        # before it: the distance the vehicle has actually travelled, which is
        # what a vertical profile is read against.
        #
        # Accumulated only BELOW THE ENTRY INTERFACE. Above it the vehicle is
        # in orbit and covers tens of thousands of kilometres that have nothing
        # to do with a descent profile; counting them put the landing eighty
        # thousand kilometres along its own path.
        # Measured on the sphere between consecutive positions, and REFUSED
        # when it is not physically possible. A recording carries the odd
        # corrupt position - one sample on this flight put the vehicle a
        # quarter of the way round the planet between two frames 66 m apart -
        # and a cumulative sum has no way to recover from one. Anything beyond
        # three times what the speed allows in the elapsed time is not a step,
        # it is a defect, and it contributes nothing.
        step = 0.0
        if track and f(r, "altitude") < 120000.0:
            prev = track[-1]
            raw = great_circle(prev["lat"], prev["lon"], lat, lon)
            allowed = 3.0 * max(f(r, "speed"), 1.0) * max(f(r, "t") - prev["t"], 0.02) + 200.0
            step = raw if raw <= allowed else 0.0
        track.append({
            "t": f(r, "t"),
            "s": (track[-1]["s"] + step) if track else 0.0,
            "x": fx,
            "y": fy,
            "h": f(r, "h_agl"),
            "v": f(r, "speed"),
            "m": f(r, "mach"),
            "bank": f(r, "bank_deg"),
            "bcmd": f(r, "bank_cmd"),
            "aoa": f(r, "aoa_deg"),
            "acmd": f(r, "aoa_cmd"),
            "href": f(r, "href"),
            "phase": r["phase"],
            "leg": r.get("leg", ""),
            "hacx": f(r, "hac_x"),
            "hacy": f(r, "hac_y"),
            "hacr": f(r, "hac_r2"),
            "zlo": f(r, "zone_lo"),
            "zhi": f(r, "zone_hi"),
            "zin": f(r, "zone_in"),
            "dcross": f(r, "plan_dcross"),
            "rtleg": f(r, "rt_leg") if r.get("rt_leg") else -1.0,
            "rtok": f(r, "rt_ok") if r.get("rt_ok") else 0.0,
            "rtjoin": f(r, "rt_join") if r.get("rt_join") else 0.0,
            "ceil": f(r, "aoa_ceil"),
            "rcs": max(abs(f(r, "rcs_roll")), abs(f(r, "rcs_pitch")),
                       abs(f(r, "rcs_yaw"))),
            "q": f(r, "dynp"),
            "lat": lat,
            "lon": lon,
        })

    # The weave: how far the flown ground track strayed from the straight line
    # it was meant to be holding during the entry.
    #
    # The line the corridor law actually holds is the great circle to the plan's
    # aim point, and the recording does not carry it. What it does carry is
    # where the entry STARTED and where the runway is, and the great circle
    # between those two is the same line to within the aim's own offset - which
    # is small against the excursions being looked for. Stated here rather than
    # in the drawing, because a proxy that is not labelled is a lie.
    entry_start = next((s for s in track
                        if s["phase"] in ("TEMP CTRL", "EQ GLIDE")), None)
    if entry_start:
        lat0r = math.radians(entry_start["lat"])
        lon0r = math.radians(entry_start["lon"])
        brg0 = bearing(entry_start["lat"], entry_start["lon"], thr[0], thr[1])
        # Unit normal of the great circle through the start on that bearing.
        cl, sl = math.cos(lat0r), math.sin(lat0r)
        co, so = math.cos(lon0r), math.sin(lon0r)
        up = (cl * co, cl * so, sl)
        east = (-so, co, 0.0)
        north = (up[1] * east[2] - up[2] * east[1],
                 up[2] * east[0] - up[0] * east[2],
                 up[0] * east[1] - up[1] * east[0])
        tr = tuple(north[i] * math.cos(brg0) + east[i] * math.sin(brg0) for i in range(3))
        nx = up[1] * tr[2] - up[2] * tr[1]
        ny = up[2] * tr[0] - up[0] * tr[2]
        nz = up[0] * tr[1] - up[1] * tr[0]
        nl = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
        nx, ny, nz = nx / nl, ny / nl, nz / nl
        for p in track:
            plat, plon = math.radians(p["lat"]), math.radians(p["lon"])
            px = math.cos(plat) * math.cos(plon)
            py = math.cos(plat) * math.sin(plon)
            pz = math.sin(plat)
            dot = max(-1.0, min(1.0, px * nx + py * ny + pz * nz))
            p["weave"] = 6371010.0 * math.asin(dot)
    else:
        for p in track:
            p["weave"] = 0.0

    # Thin the track for the canvas: keep half-second spacing plus every sample
    # where the phase or the leg changes, so no transition is lost.
    thinned = []
    last_t = -1e9
    for i, s in enumerate(track):
        changed = i > 0 and (track[i - 1]["phase"] != s["phase"]
                             or track[i - 1]["leg"] != s["leg"])
        if changed or s["t"] - last_t >= 0.5:
            thinned.append(s)
            last_t = s["t"]
    track = thinned

    # The alignment circle the terminal phase was holding at handover, and the
    # one it was holding at the end. Both, because they are not the same.
    hac_first = next((s for s in track if s["hacr"] > 0.0), None)
    hac_last = next((s for s in reversed(track) if s["hacr"] > 0.0), None)

    # The events every panel marks. Taken from the phase and leg transitions of
    # the recording itself, never inferred from the curves.
    events = []

    def first(pred):
        return next((s for s in track if pred(s)), None)

    def mark(label, s):
        if s:
            events.append({"label": label, "t": s["t"], "x": s["x"], "y": s["y"],
                           "h": s["h"], "v": s["v"]})

    mark("аеродинаміка", first(lambda s: s["phase"] in ("TEMP CTRL", "EQ GLIDE")))
    mark("Мах 9", first(lambda s: 0.1 < s["m"] < 9.0
                        and s["phase"] not in ("STANDBY", "DEORBIT", "BURN", "PREENTRY")))
    handover = first(lambda s: s["phase"] == "TAEM")
    if handover:
        mark("передача (зона)" if handover["zin"] > 0.5 else "передача (запобіжник)", handover)
    # The cone legs are gone; the route's own milestones replace them.
    mark("маршрут веде", first(lambda s: s["rtok"] > 0.5))
    mark("фінальна пряма", first(lambda s: s["rtok"] > 0.5 and s["rtleg"] >= 2.5))
    mark("PREFINAL", first(lambda s: s["leg"] == "PREFINAL"))
    mark("вирівнювання", first(lambda s: s["leg"] == "FLARE"))
    mark("торкання", first(lambda s: s["leg"] == "ROLLOUT"))
    mark("зупинка", first(lambda s: s["leg"] == "STOPPED"))

    # The glide slope the vehicle was flown down, from the vehicle profile:
    # a steep outer segment aimed short of the threshold and a shallow inner
    # one aimed past it, which is the two-segment path the terminal phase
    # holds. Drawn at its true angle, so the panel must keep equal scales.
    slope = None
    try:
        prof = io.open(os.path.join(ROOT, "config", "vehicles",
                                    "DeltaGlider.cfg"), encoding="utf-8").read()

        def num(key, default):
            m = re.search(r"^%s\s*=\s*([-+\d.]+)" % key, prof, re.M)
            return float(m.group(1)) if m else default

        slope = {
            "outer": num("outer_glide_slope_deg", 20.0),
            "inner": num("inner_glide_slope_deg", 1.5),
            "steepAim": num("steep_aim_point", 2000.0),
            "flatAim": num("touchdown_aim_point", 554.0),
            "flare": num("flare_entry_height", 800.0),
        }
    except OSError:
        pass

    # PATH REFERENCED TO THE THRESHOLD, on the list that is written out.
    #
    # It was done before thinning, and the thinned list carried a mixture of
    # referenced and unreferenced values - the landing read as eleven thousand
    # kilometres past the runway on the profile. Done here it cannot: this is
    # the last thing that touches the track.
    #
    # The crossing is looked for among the ROLLOUT and STOPPED samples, because
    # in orbit the along-axis coordinate passes through zero several times and
    # any of those would do as a "threshold".
    if track:
        tail = [p for p in track if p["leg"] in ("ROLLOUT", "STOPPED")]
        if not tail:
            tail = track[int(len(track) * 0.8):]
        ref = min(tail, key=lambda p: abs(p["x"]))["s"]
        for p in track:
            p["s"] -= ref

    data = {
        "corridor": 50000.0,
        "slope": slope,
        "runway": {
            "thr": [0.0, 0.0],
            "far": [great_circle(thr[0], thr[1], other[0], other[1]), 0.0],
            "width": rw["width"],
            "end": end,
            "heading": (math.degrees(landing) + 360.0) % 360.0,
        },
        "track": track,
        "events": events,
        "hac_first": hac_first,
        "hac_last": hac_last,
    }

    tmpl = io.open(os.path.join(HERE, "flightlook.tmpl.html"), encoding="utf-8").read()
    html = tmpl.replace("__DATA__", json.dumps(data))
    io.open(args.out, "w", encoding="utf-8").write(html)
    print("wrote %s  (%d samples, threshold %d, landing heading %.1f)"
          % (args.out, len(track), end, data["runway"]["heading"]))
    if args.open:
        subprocess.Popen(["cmd", "/c", "start", "chrome", os.path.abspath(args.out)])


if __name__ == "__main__":
    main()
