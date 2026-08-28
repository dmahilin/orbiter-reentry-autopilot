#!/usr/bin/env python3
"""Scores entry guidance gains across a spread of entry conditions.

Tuning against one nominal entry produces gains that are excellent at that
entry and nowhere else. This runs a dispersion grid and scores the worst case,
which is the number that matters: the autopilot has to survive the entry it
gets, not the entry it was tuned on.

The cost function is the part that cannot be automated. An optimiser minimises
exactly what it is given, so the weights below are a statement of intent and
are meant to be argued with:

  touchdown         the whole point, and it is scored FIRST because it is what
                    the vehicle is for. Along the runway the unit is 200 m, which
                    is the spread three good flights actually showed; across it
                    the unit is 5 m, because the runway is 45 m wide and the
                    recorded flights land within 3; sink is charged against the
                    2 m/s the gear is designed for and rises steeply past it.
                    A run that never touches down is charged the failure cost:
                    no accuracy elsewhere buys back not landing.
  miss distance     how well the ENTRY delivered, measured once at the terminal
                    interface. 10 km is comfortably inside what TAEM can absorb,
                    so that is the unit. It stays in the score because a landing
                    reached from a bad interface state is luck, and luck does not
                    repeat across a dispersion grid.
  crossrange        same idea, and the lateral loop has less authority late, so
                    it is weighted the same as downrange.
  peak load factor  a hard requirement, not a preference. 3 g is the ceiling
                    and exceeding it is charged so steeply that no amount of
                    accuracy buys it back. DeltaGlider's structural limit is far
                    higher, but this is about how hard the vehicle is flown, not
                    about what it survives.
  tracking error    a profile that is not tracked is not a profile.
  control activity  total bank travel. Without this term the optimiser returns
                    perfect accuracy and continuous bank chatter, which costs
                    RCS propellant and looks wrong on screen.

Baseline, measured 2026-08-28 with the profile exactly as shipped (entry
attitude 40 deg, bank limit 90, drag gain 0.4, altitude rate gain 0.036):

    36 cases, 0 failures, mean cost 22.9, worst cost 133.3
    worst case: 8200 km, no crossrange, fpa -1.0, 13100 kg
                touchdown +1498 m along, 419 m off the centreline, 2.1 m/s sink

That is the number any change has to beat. It is also the first scored baseline
this project has had: before the 3-DOF model flew Orbiter's own atmosphere and
read the runway from Orbiter's own base file, the grid was scoring a vehicle in
air three times too thick aimed at a threshold 2.3 km from the real one.

Usage:
    python harness/sweep.py <entrysim.exe> <profile.cfg> [--fine]
"""

import itertools
import subprocess
import sys


# Dispersion grid. Ranges bracket what the deorbit burn will realistically
# deliver; mass covers a light and a heavy vehicle; the flight path angle spread
# is what a burn execution error produces.
# Centred on the entry geometry Orbiter's own DeltaGlider deorbit checklist
# describes: 100 km altitude about 4000 km from the target.
# MEASURED 2026-08-28 against what the deorbit solver actually delivers.
#
# These were 3600 to 4400 km, from the days when the entry attitude was fifty
# degrees and the vehicle glided about that far. At forty degrees it glides more
# than twice as far, and the burn solver knows it: on the 400 km deorbit it
# reported a window of 7311 to 21365 km, aimed at 10683 nominal, and put the
# interface 9206 km from the runway.
#
# So every case in the old grid was an entry that could not reach the runway
# from the start, and one of them scored a touchdown 2852 km short. A dispersion
# grid centred outside the vehicle's own footprint is not a dispersion of
# anything.
RANGES_KM = [8200, 9200, 10200]
CROSS_KM = [-400, 0, 400]
FPA_DEG = [-1.0, -1.4]
# The heavy case used to be 17000 kg. That is above the entry mass limit the
# profile now derives from the measured pitch authority curve - about 13110 kg -
# so every heavy case in the grid was an entry the vehicle is not allowed to fly
# and could not have controlled. Bracketing the limit instead: one comfortably
# under, one on it.
MASS_KG = [11000, 13100]

# The interface the burn solver aims at, from the same flight: 7551 m/s at
# 92.7 km. The entry interface altitude is not a free choice either - it falls
# out of entryInterfaceAltitude() from the vehicle's mass over area, and for this
# glider that is 97 km.
ENTRY_SPEED = 7550.0
ENTRY_ALT = 93000.0


def run(exe, profile, aoa, bank, drag_gain, altrate_gain, rng, cross, fpa, mass):
  cmd = [exe, profile,
         "--speed", str(ENTRY_SPEED), "--alt", str(ENTRY_ALT),
         "--range", str(rng), "--cross", str(cross), "--fpa", str(fpa),
         "--mass", str(mass), "--aoa", str(aoa), "--maxbank", str(bank),
         "--draggain", str(drag_gain), "--altrategain", str(altrate_gain),
         "--quiet", "1"]
  out = subprocess.run(cmd, capture_output=True, text=True)
  line = out.stdout.strip()
  if not line:
    return None
  parts = line.split(",")
  if len(parts) != 16:
    return None
  (ok, t, miss, cross_out, peak_d, peak_g, peak_q, rms, reversals, travel,
   landed, td_along, td_cross, td_speed, td_sink, td_hdg) = parts
  return {
      "ok": int(ok),
      "time": float(t),
      "miss": float(miss),
      "cross": float(cross_out),
      "peak_drag": float(peak_d),
      "peak_g": float(peak_g),
      "peak_q": float(peak_q),
      "rms": float(rms),
      "reversals": int(reversals),
      "travel": float(travel),
      "landed": int(landed),
      "td_along": float(td_along),
      "td_cross": float(td_cross),
      "td_speed": float(td_speed),
      "td_sink": float(td_sink),
      "td_hdg": float(td_hdg),
  }


# The aim point and what the gear is designed for, read from the profile rather
# than copied from it.
DESIGN_SINK = 2.0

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

AIM_POINT_M = profile_value("touchdown_aim_point", 670.0)
DESIGN_SPEED = profile_value("touchdown_speed", 150.0)


def cost(r):
  """What one run is worth. Lower is better; 1e6 means it did not fly.

  Every weight here is a statement of intent and is meant to be argued with. An
  optimiser minimises exactly what it is given: leave out the control activity
  term and it returns perfect accuracy with continuous bank chatter, leave out
  the touchdown terms and it returns a beautiful entry that arrives at the
  interface and then crashes.
  """
  if r is None or not r["ok"]:
    return 1e6
  if not r["landed"]:
    # Reached the terminal interface and never touched down. Not a near miss:
    # the vehicle is somewhere off the end of the run having failed to land.
    return 1e5

  return (
      # The landing.
      abs(r["td_along"] - AIM_POINT_M) / 200.0
      + abs(r["td_cross"]) / 5.0
      + max(0.0, abs(r["td_sink"]) - DESIGN_SINK) ** 2 * 4.0
      + abs(r["td_speed"] - DESIGN_SPEED) / 15.0
      + abs(r["td_hdg"]) / 2.0
      # How it was delivered to the terminal interface.
      + abs(r["miss"]) / 10.0
      + abs(r["cross"]) / 10.0
      # Hard limits and control activity.
      + max(0.0, r["peak_g"] - 3.0) * 200.0
      + r["rms"] / 1.0
      + r["travel"] / 400.0)


def evaluate(exe, profile, aoa, bank, drag_gain, altrate_gain):
  worst = 0.0
  total = 0.0
  failures = 0
  worst_case = None
  cases = list(itertools.product(RANGES_KM, CROSS_KM, FPA_DEG, MASS_KG))
  for rng, cross, fpa, mass in cases:
    r = run(exe, profile, aoa, bank, drag_gain, altrate_gain, rng, cross, fpa, mass)
    c = cost(r)
    if r is None or not r["ok"]:
      failures += 1
    total += c
    if c > worst:
      worst = c
      worst_case = (rng, cross, fpa, mass, r)
  return {
      "worst": worst,
      "mean": total / len(cases),
      "failures": failures,
      "cases": len(cases),
      "worst_case": worst_case,
  }


def main():
  if len(sys.argv) < 3:
    print(__doc__)
    return 2
  exe, profile = sys.argv[1], sys.argv[2]
  fine = "--fine" in sys.argv

  # Around what the profile actually carries, and the profile is the only source
  # of truth for a starting point.
  #
  # These lists used to be centred on an entry attitude of fifty degrees with
  # drag gains of 0.002 to 0.006 and bank limits near eighty. The shipped profile
  # has forty degrees, a drag gain of 0.4, an altitude rate gain of 0.036 and a
  # bank limit of ninety - an order of magnitude away on two of the four. Every
  # sweep ever run therefore scored a controller nobody flies, and the winner it
  # nominated could not be adopted without changing the vehicle out from under
  # the measurements that justify the profile.
  #
  # Fifty degrees is also no longer a candidate at all: it cannot be held. See
  # doc/pitch-authority.md.
  if fine:
    candidates = itertools.product([38, 40, 42], [85, 90, 95],
                                   [0.3, 0.4, 0.5], [0.024, 0.036, 0.048])
  else:
    candidates = itertools.product([40, 44], [90],
                                   [0.2, 0.4, 0.8], [0.018, 0.036, 0.072])

  print("%4s %5s %7s %9s | %8s %8s %6s" %
        ("aoa", "bank", "dragG", "altrateG", "worst", "mean", "fails"))
  results = []
  for aoa, bank, dg, ag in candidates:
    s = evaluate(exe, profile, aoa, bank, dg, ag)
    results.append(((aoa, bank, dg, ag), s))
    print("%4d %5d %7.2f %9.4f | %8.2f %8.2f %6d" %
          (aoa, bank, dg, ag, s["worst"], s["mean"], s["failures"]))

  results.sort(key=lambda r: (r[1]["failures"], r[1]["worst"]))
  best, score = results[0]
  print()
  print("best by worst case: aoa %d, bank %d, drag_gain %.2f, altrate_gain %.4f" % best)
  print("  worst cost %.2f, mean cost %.2f, %d of %d cases failed" %
        (score["worst"], score["mean"], score["failures"], score["cases"]))
  if score["worst_case"]:
    rng, cross, fpa, mass, r = score["worst_case"]
    print("  worst case: range %d km, cross %d km, fpa %.1f deg, mass %d kg" %
          (rng, cross, fpa, mass))
    if r:
      print("    miss %.1f km, cross %.1f km, peak %.2f g, rms %.2f, travel %.0f deg" %
            (r["miss"], r["cross"], r["peak_g"], r["rms"], r["travel"]))
  return 0


if __name__ == "__main__":
  sys.exit(main())
