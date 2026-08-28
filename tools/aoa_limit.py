"""The dynamic pressure at which an angle of attack stops being holdable.

This needs no fitted parameter at all, which is why it is separate from any
attempt to identify the aerodynamics.

In trimmed flight the moments balance, so whatever the pitch jets are doing is
exactly the part of the aerodynamic moment the elevator could not reach. The
elevator's contribution scales with dynamic pressure and so does the moment it
opposes, so their difference stays a fixed fraction of q; the jets are a
constant torque and therefore cover a share that shrinks as q rises. Writing the
jet share as a coefficient per pascal,

    j(aoa) = T_rcs * jet_level / q            [rad/s2 per Pa]

the attitude is lost where the jets reach full command:

    q_max(aoa) = T_rcs / j(aoa)

T_rcs is the vacuum measurement, so nothing aerodynamic enters the answer. The
only requirement is that the sample be trimmed and the elevator already on its
stop, and the flight recordings say it is on its stop for the whole entry.
"""
import csv
import sys

import numpy as np

RCS_PITCH_ACCEL = 0.11101   # [rad/s2] MEASURED in vacuum by RcsCheck
RATE_QUIET = 0.004          # [rad/s]
WINDOW = 1.5                # [s]


def load(path):
    num = "t aoa_act dynp elevator rcs_pitch p_rate mach".split()
    out = {c: [] for c in num}
    out["phase"] = []
    with open(path, newline="") as fh:
        for row in csv.DictReader(fh):
            try:
                vals = [float(row[c]) for c in num]
            except (ValueError, TypeError, KeyError):
                continue
            for c, v in zip(num, vals):
                out[c].append(v)
            out["phase"].append((row.get("phase") or "").strip())
    for c in num:
        out[c] = np.array(out[c])
    return out


def main():
    paths = sys.argv[1:] or [r"C:/Orbiter2024/deorb_flight_400km_overshoot.csv"]
    aoa, q, e, r, mach = [], [], [], [], []
    for path in paths:
        d = load(path)
        t, w = d["t"], d["p_rate"]
        quiet = np.abs(w) < RATE_QUIET
        for i in np.flatnonzero(quiet):
            a, b = np.searchsorted(t, t[i] - WINDOW), np.searchsorted(t, t[i] + WINDOW)
            if a >= b or not quiet[a:b].all():
                continue
            if d["dynp"][i] < 50.0 or d["phase"][i] in ("", "STANDBY", "ROLLOUT"):
                continue
            aoa.append(d["aoa_act"][i]); q.append(d["dynp"][i])
            e.append(d["elevator"][i]); r.append(d["rcs_pitch"][i])
            mach.append(d["mach"][i])
    aoa, q, e, r, mach = (np.array(x) for x in (aoa, q, e, r, mach))
    print("%d trimmed samples from %d recording(s)" % (len(aoa), len(paths)))

    same = np.sign(e) == np.sign(r)
    live = np.abs(r) > 0.02
    print("elevator and jets push the same way in %.0f%% of the samples where the "
          "jets are doing anything" % (100.0 * same[live].mean()))
    print("elevator on its stop (|level| > 0.99) in %.0f%% of samples above 15 deg"
          % (100.0 * (np.abs(e)[aoa > 15.0] > 0.99).mean()))

    print("\n  %5s %7s %9s %8s %8s %12s %11s" %
          ("aoa", "n", "q median", "elev", "jets", "jet/Pa", "q max"))
    for lo in range(0, 50, 5):
        s = (aoa >= lo) & (aoa < lo + 5) & (np.abs(e) > 0.99)
        if s.sum() < 30:
            continue
        share = np.median(RCS_PITCH_ACCEL * np.abs(r[s]) / q[s])
        print("  %5.1f %7d %9.0f %8.3f %8.3f %12.3e %9.0f Pa" %
              (lo + 2.5, s.sum(), np.median(q[s]), np.median(np.abs(e[s])),
               np.median(np.abs(r[s])), share,
               RCS_PITCH_ACCEL / share if share > 0 else float("inf")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
