"""Score one recorded flight, the same way every time.

    python tools/score.py [path-to-csv]

Every number here has cost a debugging session to get right, so they are
computed once, in one place, rather than in a fresh throwaway script per
landing. Two in particular:

  * The height error is h_agl - href, NOT altitude - href. altitude comes from
    VESSEL::GetAltitude(), which the SDK header documents as measured from the
    mean sphere; href is measured from the runway. Subtracting one from the
    other adds the field elevation - 5.0 m at the Shuttle Landing Facility - to
    every answer, which is enough to turn a mean error of -0.9 m into a reported
    +4.1 m with the sign wrong.

  * Bank and angle of attack come from bank_act and aoa_act. The columns
    bank_deg and aoa_deg carried the COMMAND until 2026-08-27, and a rollout
    that ended with the vehicle on its back was reported as holding zero bank.
    Recordings written before that date still have the old meaning.

Slip is meaningless below a few metres per second, so the rollout numbers are
taken while the vehicle is still rolling rather than over the whole stop.
"""
import csv
import math
import os
import sys

DEFAULT = r"C:/Orbiter2024/deorb_flight_DeltaGlider.csv"

# The aim point and the requirement, so the report says what it is judging
# against rather than leaving the reader to remember.
ERROR_LIMIT = 10.0       # m, below 1000 m, set by the project owner
RUNWAY_LENGTH = 5131.0   # m, Shuttle Landing Facility 33


def profile_value(key, default, path="config/vehicles/DeltaGlider.cfg"):
  """One source of truth for a number the profile already states.

  Both this and tools/score.py carried their own copy of the aim point, and a
  copy of a number that lives somewhere else is a number that will disagree with
  it. It did: the profile moved to 507 m and the score went on judging against
  670, which made the comparison that justified the move meaningless.
  """
  try:
    with open(path) as fh:
      for line in fh:
        line = line.split("#", 1)[0]
        if "=" not in line:
          continue
        name, _, value = line.partition("=")
        if name.strip() == key:
          return float(value)
  except (OSError, ValueError):
    pass
  return default

# Read, not copied. This was 670.0 written out here, and when the profile moved
# to 507 the score went on judging against the old number.
AIM_POINT = profile_value("touchdown_aim_point", 670.0)


def load(path):
    rows = []
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            try:
                float(r["t"])
                float(r["veh_x"])
            except (ValueError, TypeError, KeyError):
                continue
            rows.append(r)
    return rows


def num(r, key, default=0.0):
    try:
        return float(r.get(key) or default)
    except (ValueError, TypeError):
        return default


def height(r):
    """What the guidance regulates. Falls back for recordings made before h_agl."""
    if "h_agl" in r and (r.get("h_agl") or "").strip():
        return num(r, "h_agl")
    return num(r, "altitude")


def sink(r):
    return num(r, "speed") * math.sin(math.radians(num(r, "fpa_deg")))


def bank(r):
    return num(r, "bank_act") if (r.get("bank_act") or "").strip() else num(r, "bank_deg")


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT
    rows = load(path)
    if not rows:
        print("no usable samples in " + path)
        return 1

    legacy = not (rows[0].get("h_agl") or "").strip()
    print("=" * 72)
    print("%s   %d samples, %.0f s" % (os.path.basename(path), len(rows),
                                       num(rows[-1], "t") - num(rows[0], "t")))
    if legacy:
        print("  NOTE: no h_agl column - heights are on the mean-sphere datum and")
        print("        every error below is the field elevation too high.")
    print("=" * 72)

    engaged = next((r for r in rows if (r.get("phase") or "").strip()
                    not in ("", "STANDBY")), None)
    if engaged:
        print("engaged  t=%.1f  h=%.0f m  V=%.0f m/s  M %.2f  q=%.0f Pa  range=%.0f km"
              % (num(engaged, "t"), height(engaged), num(engaged, "speed"),
                 num(engaged, "mach"), num(engaged, "dynp"), num(engaged, "range_km")))

    print("\nlegs")
    print("  %-10s %-9s %8s %9s %8s %9s %9s" %
          ("phase", "leg", "t", "height", "V", "href", "error"))
    seen = set()
    for r in rows:
        k = ((r.get("phase") or "").strip(), (r.get("leg") or "").strip())
        if k in seen:
            continue
        seen.add(k)
        print("  %-10s %-9s %8.1f %9.1f %8.1f %9.1f %+9.1f" %
              (k[0], k[1], num(r, "t"), height(r), num(r, "speed"),
               num(r, "href"), height(r) - num(r, "href")))

    td = next((i for i, r in enumerate(rows)
               if (r.get("leg") or "").strip() in ("ROLLOUT", "STOPPED")), None)
    if td is None:
        print("\nNEVER REACHED THE RUNWAY. last: h=%.0f m, V=%.0f m/s, %+.0f m along, %+.0f m across"
              % (height(rows[-1]), num(rows[-1], "speed"),
                 num(rows[-1], "veh_x"), num(rows[-1], "veh_y")))
        return 1

    # The flight ends at wheel stop, not at the end of the file.
    #
    # The recorder keeps writing for as long as the module is loaded, so anything
    # the pilot does afterwards lands in the same file. On 2026-08-27 a vehicle
    # that had rolled to a clean stop at +2289 m in 21 s was flown off again by
    # hand and climbed to 8502 m, and this script counted that take-off as part
    # of the rollout: 20.9 degrees of bank and 146.8 of sideslip reported against
    # a rollout whose real figures were hundredths of a degree. Scoring stops
    # where the vehicle does.
    stop = len(rows)
    for i in range(td, len(rows)):
        if num(rows[i], "speed") < 1.0 and all(
                num(rows[j], "speed") < 1.0 for j in range(i, min(i + 20, len(rows)))):
            stop = min(i + 20, len(rows))
            break
    rows = rows[:stop]

    t, prev, end = rows[td], rows[td - 1], rows[-1]
    print("\ntouchdown")
    print("  %+.0f m past the threshold   (aim point %+.0f, so %s by %.0f m)"
          % (num(t, "veh_x"), AIM_POINT,
             "short" if num(t, "veh_x") < AIM_POINT else "long",
             abs(AIM_POINT - num(t, "veh_x"))))
    print("  %+.0f m off the centreline,  %.1f m/s,  sink %.2f m/s,  bank %+.2f deg"
          % (num(t, "veh_y"), num(t, "speed"), abs(sink(prev)), bank(t)))

    rolling = [r for r in rows[td:] if num(r, "speed") > 5.0]
    if rolling:
        brake = max(num(r, "wheelbrake") for r in rolling) if "wheelbrake" in rows[0] else float("nan")
        print("\nrollout")
        print("  |bank| max %.2f deg, |slip| max %.2f deg, wheel brake max %.2f"
              % (max(abs(bank(r)) for r in rolling),
                 max(abs(num(r, "slip")) for r in rolling), brake))
        print("  stopped %+.0f m past the threshold (%.0f%% of the runway), %+.0f m off"
              % (num(end, "veh_x"), 100.0 * num(end, "veh_x") / RUNWAY_LENGTH,
                 num(end, "veh_y")))

    # Airborne samples only. The requirement is about the approach; on the
    # rollout there is no vertical reference to be right or wrong about, and
    # counting those samples put 520 failures into a flight that flew the slope
    # to within five metres.
    low = [r for r in rows[:td]
           if 0.0 < height(r) <= 1000.0 and num(r, "href") > 0.0]
    if low:
        e = [height(r) - num(r, "href") for r in low]
        over = sum(1 for x in e if abs(x) > ERROR_LIMIT)
        print("\nglide slope below 1000 m")
        print("  %d samples, mean %+.1f m, spread %+.1f to %+.1f" %
              (len(e), sum(e) / len(e), min(e), max(e)))
        print("  beyond the %.0f m requirement: %d samples%s"
              % (ERROR_LIMIT, over, "" if over == 0 else "   <-- FAILS"))

    straight = [r for r in rows if (r.get("leg") or "").strip() in ("PREFINAL", "FLARE")]
    if straight:
        print("\nlateral on the straight (entered %.0f m off)"
              % abs(num(straight[0], "veh_y")))
        for mark in (-8000.0, -6000.0, -4000.0, -2000.0, -1000.0, 0.0):
            c = min(straight, key=lambda r: abs(num(r, "veh_x") - mark))
            print("  %5.0f m out: %6.1f m off" % (-mark, abs(num(c, "veh_y"))))

    hold = [r for r in rows[:td] if height(r) <= 30.0 and
            (r.get("leg") or "").strip() == "FLARE"]
    if hold:
        print("\nthe last thirty metres, where the touchdown point is decided")
        print("  %8s %8s %9s %9s" % ("height", "sink", "reference", "difference"))
        for r in hold[::max(1, len(hold) // 8)]:
            print("  %8.1f %8.2f %9.2f %+9.2f" %
                  (height(r), sink(r), num(r, "hdot_ref"), sink(r) - num(r, "hdot_ref")))
        d = [sink(r) - num(r, "hdot_ref") for r in hold]
        print("  mean %+.2f m/s against the reference (negative means sinking faster)"
              % (sum(d) / len(d)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
