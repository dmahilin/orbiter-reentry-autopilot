"""What it actually costs to hold an angle of attack, measured, not derived.

Differentiating the recorded pitch rate to get an angular acceleration does not
work: the jets are commanded at every frame and the resulting acceleration
signal is as large as the thing being fitted, so a least squares over the whole
flight explains nothing. This takes the other route and uses only samples where
the vehicle is not accelerating in pitch at all.

On such a sample the moments balance:

    0 = M_aero(aoa) q + k_e e + T_rcs r

so the aerodynamic moment is whatever the elevator and the jets are holding
against, and it is read straight off the recording with no derivative anywhere.
T_rcs is the vacuum measurement from RcsCheck, which no aerodynamics could have
contaminated, so the only unknowns are the aerodynamic curve and the elevator.

Steady means: the pitch rate is small and stays small across a window, so the
vehicle is genuinely trimmed rather than passing through.
"""
import csv
import math
import sys

import numpy as np

ELEVATOR_DELAY = 1.0
RCS_PITCH_ACCEL = 0.11101      # [rad/s2] MEASURED in vacuum
PMI_X, CROSS_Y, ROT_DRAG_X = 15.5, 186.9, 0.10

RATE_QUIET = 0.004             # [rad/s] 0.23 deg/s
WINDOW = 1.5                   # [s] the rate must stay quiet this long


def load(path):
    num = "t aoa_act dynp elevator rcs_pitch p_rate mach speed altitude".split()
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


def elevator_position(t, cmd):
    pos = np.zeros_like(cmd)
    for i in range(1, len(cmd)):
        dt = t[i] - t[i - 1]
        if dt <= 0.0 or dt > 1.0:
            pos[i] = cmd[i]
            continue
        d = cmd[i] - pos[i - 1]
        pos[i] = pos[i - 1] + math.copysign(min(abs(d), dt / ELEVATOR_DELAY), d)
    return pos


def steady_mask(t, w, q, phase):
    quiet = np.abs(w) < RATE_QUIET
    ok = np.zeros(len(t), dtype=bool)
    j = 0
    for i in range(len(t)):
        if not quiet[i]:
            continue
        # every sample within the window before and after must also be quiet
        a, b = np.searchsorted(t, t[i] - WINDOW), np.searchsorted(t, t[i] + WINDOW)
        if a < b and quiet[a:b].all():
            ok[i] = True
    ok &= q > 50.0
    ok &= np.array([p not in ("", "STANDBY", "ROLLOUT") for p in phase])
    return ok


def main():
    paths = sys.argv[1:] or [r"C:/Orbiter2024/deorb_flight_400km_overshoot.csv"]
    rows = []
    for path in paths:
        d = load(path)
        pos = elevator_position(d["t"], d["elevator"])
        m = steady_mask(d["t"], d["p_rate"], d["dynp"], d["phase"])
        print("%-44s %6d steady of %6d" % (path.split("/")[-1], m.sum(), len(m)))
        for i in np.flatnonzero(m):
            rows.append((d["aoa_act"][i], d["dynp"][i], pos[i], d["rcs_pitch"][i],
                         d["mach"][i]))
    if len(rows) < 200:
        print("not enough trimmed samples")
        return 1
    aoa, q, e, r, mach = (np.array(x) for x in zip(*rows))

    # The aerodynamic angular acceleration per pascal, held against by the
    # elevator and the jets, binned by angle of attack.
    print("\n  %5s %7s %9s %9s %9s   %11s %11s" %
          ("aoa", "n", "q mean", "elev mean", "jet mean", "aero/Pa", "elev/unit"))
    table = []
    for lo in range(0, 50, 5):
        s = (aoa >= lo) & (aoa < lo + 5)
        if s.sum() < 30:
            continue
        # 0 = a q + k e + T r, one equation per sample, two unknowns a and k
        # when the bin has a spread of q. Solve the bin for a with k shared,
        # so first collect and solve globally below; report the raw means here.
        table.append((lo + 2.5, s))
        print("  %5.1f %7d %9.0f %9.3f %9.3f" %
              (lo + 2.5, s.sum(), q[s].mean(), e[s].mean(), r[s].mean()))

    # Global solve: unknowns are one aero coefficient per populated bin plus the
    # single elevator effectiveness shared by all of them.
    cols = len(table) + 1
    A = np.zeros((len(aoa), cols))
    for j, (_, s) in enumerate(table):
        A[s, j] = q[s]
    A[:, -1] = e
    y = -RCS_PITCH_ACCEL * r
    sol, *_ = np.linalg.lstsq(A, y, rcond=None)
    k_e = sol[-1]
    resid = y - A @ sol
    print("\n  elevator effectiveness %+.5f rad/s2 per unit per Pa" % k_e)
    print("  residual rms %.5f against jet-term rms %.5f" % (resid.std(), y.std()))

    print("\n  angle of attack, what holds it, and where it runs out")
    print("  %5s %13s %12s %14s" %
          ("aoa", "aero rad/s2/Pa", "elevator", "jets exhausted"))
    for (centre, _), a in zip(table, sol[:-1]):
        need = abs(a / k_e) if k_e else float("nan")
        gap = abs(a) - abs(k_e)
        limit = "%.0f Pa" % (RCS_PITCH_ACCEL / gap) if gap > 0 else "never"
        print("  %5.1f %13.3e %11.0f%% %14s" % (centre, a, 100.0 * need, limit))
    return 0


if __name__ == "__main__":
    sys.exit(main())
