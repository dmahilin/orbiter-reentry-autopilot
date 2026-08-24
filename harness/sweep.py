#!/usr/bin/env python3
"""Scores entry guidance gains across a spread of entry conditions.

Tuning against one nominal entry produces gains that are excellent at that
entry and nowhere else. This runs a dispersion grid and scores the worst case,
which is the number that matters: the autopilot has to survive the entry it
gets, not the entry it was tuned on.

The cost function is the part that cannot be automated. An optimiser minimises
exactly what it is given, so the weights below are a statement of intent and
are meant to be argued with:

  miss distance     the point of the exercise. 10 km at the terminal interface
                    is comfortably inside what TAEM can absorb, so that is the
                    unit.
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
RANGES_KM = [3600, 4000, 4400]
CROSS_KM = [-400, 0, 400]
FPA_DEG = [-1.0, -1.4]
MASS_KG = [13000, 17000]

ENTRY_SPEED = 7300.0
ENTRY_ALT = 100000.0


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
  if len(parts) != 10:
    return None
  ok, t, miss, cross_out, peak_d, peak_g, peak_q, rms, reversals, travel = parts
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
  }


def cost(r):
  if r is None or not r["ok"]:
    return 1e6
  return (abs(r["miss"]) / 10.0
          + abs(r["cross"]) / 10.0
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

  if fine:
    candidates = itertools.product([48, 50, 52], [78, 80, 82],
                                   [0.2, 0.3, 0.4], [0.001, 0.002, 0.004])
  else:
    candidates = itertools.product([48, 50, 53], [78, 82, 86],
                                   [0.1, 0.2, 0.4], [0.002, 0.006])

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
