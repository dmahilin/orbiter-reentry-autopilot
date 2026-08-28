"""Height over the threshold and the vertical speed at touchdown.

The two numbers a landing is actually judged by, and neither was being reported.

  Threshold crossing height. veh_x is the distance along the runway from the
  threshold, negative before it, so the crossing is where veh_x changes sign.
  Interpolated between the two samples that bracket it rather than taken from
  the nearer one: at 130 m/s a tenth of a second sample interval is thirteen
  metres of runway and about half a metre of height.

  Touchdown sink rate. Taken from the sample BEFORE the wheels touch, because
  the sample after already has the undercarriage in it. That is the same
  convention tools/score.py uses, and the two must not disagree.

Reference points, so the numbers mean something:

  * A Shuttle crosses its threshold at about 8 m and touches down at 0.9 m/s on
    a nominal landing, with 3.0 m/s the design limit for the gear.
  * This project's own design figures are in the vehicle profile:
    touchdown_aim_point and touchdown_speed.

    python tools/threshold.py [csv ...]
"""
import csv
import math
import os
import sys

DEFAULT = [r"C:/Orbiter2024/deorb_flight_DeltaGlider.csv"]


def profile_value(key, default, path="config/vehicles/DeltaGlider.cfg"):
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


AIM_POINT = profile_value("touchdown_aim_point", 670.0)
DESIGN_SPEED = profile_value("touchdown_speed", 150.0)


def num(row, key, default=float("nan")):
  try:
    return float(row.get(key) or default)
  except (TypeError, ValueError):
    return default


def sink(row):
  return num(row, "speed") * math.sin(math.radians(num(row, "fpa_deg")))


def height(row):
  h = num(row, "h_agl")
  return h if h == h else num(row, "altitude")


def analyse(path):
  with open(path, newline="") as fh:
    rows = [r for r in csv.DictReader(fh) if (r.get("leg") or "").strip()]
  if not rows:
    print("%s: nothing to read" % os.path.basename(path))
    return

  print("=" * 74)
  print(os.path.basename(path))
  print("=" * 74)

  # --- the threshold ------------------------------------------------------
  crossing = None
  for a, b in zip(rows, rows[1:]):
    xa, xb = num(a, "veh_x"), num(b, "veh_x")
    if xa != xa or xb != xb:
      continue
    if xa < 0.0 <= xb:
      f = (0.0 - xa) / (xb - xa) if xb != xa else 0.0
      crossing = {
          "h": height(a) + f * (height(b) - height(a)),
          "v": num(a, "speed") + f * (num(b, "speed") - num(a, "speed")),
          "sink": sink(a) + f * (sink(b) - sink(a)),
          "y": num(a, "veh_y") + f * (num(b, "veh_y") - num(a, "veh_y")),
          "t": num(a, "t") + f * (num(b, "t") - num(a, "t")),
          "leg": (b.get("leg") or "").strip(),
      }
      break

  if crossing:
    print("over the threshold")
    print("  height      %8.2f m      (Shuttle nominal about 8)" % crossing["h"])
    print("  speed       %8.1f m/s    (design %.0f)" % (crossing["v"], DESIGN_SPEED))
    print("  sink        %8.2f m/s" % abs(crossing["sink"]))
    print("  off centre  %8.1f m" % crossing["y"])
    print("  leg         %8s  at t=%.1f" % (crossing["leg"], crossing["t"]))
  else:
    print("over the threshold: never crossed it (no veh_x sign change)")

  # --- touchdown ----------------------------------------------------------
  td = next((i for i, r in enumerate(rows)
             if (r.get("leg") or "").strip() in ("ROLLOUT", "STOPPED")), None)
  if td is None or td == 0:
    print("\ntouchdown: none recorded")
    return

  t, before = rows[td], rows[td - 1]
  print("\ntouchdown")
  print("  vertical    %8.2f m/s    (design limit 3.0, Shuttle nominal 0.9)"
        % abs(sink(before)))
  print("  speed       %8.1f m/s    (design %.0f)" % (num(t, "speed"), DESIGN_SPEED))
  print("  along       %8.0f m       (aim point %.0f)" % (num(t, "veh_x"), AIM_POINT))
  print("  off centre  %8.1f m" % num(t, "veh_y"))
  print("  bank        %8.2f deg" % num(t, "bank_act"))

  # The last few seconds, because a sink rate is the end of a curve and the
  # curve is what says whether the flare was flown or the vehicle simply ran
  # out of height.
  print("\n  the approach to it")
  print("  %8s %8s %9s %9s" % ("h", "sink", "speed", "x"))
  window = [r for r in rows[:td] if 0.0 < height(r) <= 30.0]
  for r in window[::max(1, len(window) // 8)]:
    print("  %8.1f %8.2f %9.1f %+9.0f"
          % (height(r), sink(r), num(r, "speed"), num(r, "veh_x")))


def main():
  for path in (sys.argv[1:] or DEFAULT):
    try:
      analyse(path)
    except OSError as exc:
      print("cannot read %s: %s" % (path, exc))
    print()
  return 0


if __name__ == "__main__":
  sys.exit(main())
