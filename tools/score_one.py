# Scores ONE set of gains over the whole dispersion grid.
#
# sweep.py exists to search gains and runs 18 combinations, 648 entries, which
# is the wrong instrument for the question "did this change make it worse". That
# question needs the SHIPPED gains and the same 36 cases the baseline was
# recorded on, and nothing else.
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "harness"))
import sweep

def main():
  if len(sys.argv) < 3:
    print("usage: score_one.py <entrysim.exe> <profile.cfg>")
    return 2
  exe, profile = sys.argv[1], sys.argv[2]
  # The shipped profile, which is what the baseline was measured at.
  s = sweep.evaluate(exe, profile, 40, 90, 0.4, 0.036)
  print("%d cases, %d failures, mean cost %.1f, worst cost %.1f" %
        (s["cases"], s["failures"], s["mean"], s["worst"]))
  if s["worst_case"]:
    rng, cross, fpa, mass, r = s["worst_case"]
    print("worst case: %d km, cross %d km, fpa %.1f, %d kg" % (rng, cross, fpa, mass))
    if r:
      print("  miss %.1f km, cross %.1f km, peak %.2f g, rms %.2f, travel %.0f deg" %
            (r["miss"], r["cross"], r["peak_g"], r["rms"], r["travel"]))
  return 0

if __name__ == "__main__":
  sys.exit(main())
