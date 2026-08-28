"""Recover the DeltaGlider's pitch dynamics from a recorded flight.

The question this exists to answer is why the vehicle cannot hold forty degrees
of angle of attack, and the honest way to answer it is to measure the moments
rather than to compute them from the vessel source and hope the force model was
transcribed correctly.

The equation of motion about the pitch axis is

    I dw/dt = M_aero(aoa) q + k_e e + T_rcs r - c w q

with e the elevator POSITION, r the jet command and w the body pitch rate. Every
term except M_aero, k_e and c is recorded. Divide through by I and the whole
thing is linear in the unknowns, so the fit is an ordinary least squares with
M_aero represented on a grid of hat functions in angle of attack. Dividing by I
also removes the vessel mass from the problem, which the recorder does not write
and which would otherwise have to be assumed.

Two things the fit is checked against, neither of them fitted:

  * the jet term must come out at the 0.111 rad/s2 that RcsCheck measured in
    vacuum, where there is no aerodynamics to confuse it;
  * the damping term must come out near S_y r_x / I from SetRotDrag.

If those two land, the aerodynamic curve in the same fit can be believed.

The elevator POSITION is not recorded and is not the same as the command:
DeltaGlider.cpp:1058 creates the elevator with a delay of 1.0 s, so the surface
takes a second to travel from neutral to full and lags every command the loop
issues. The position is reconstructed here by integrating that rate limit.
"""
import csv
import math
import sys

import numpy as np

# SOURCE DeltaGlider.cpp:1058, the sixth argument of CreateControlSurface3.
ELEVATOR_DELAY = 1.0     # [s] neutral to full
# SOURCE DeltaGlider.cpp:893 SetCrossSections y, and :1070 SetRotDrag x.
CROSS_Y, ROT_DRAG_X = 186.9, 0.10
# SOURCE DeltaGlider.cpp:895 SetPMI x.
PMI_X = 15.5
# MEASURED RcsCheck in vacuum, config/vehicles/DeltaGlider.cfg.
RCS_PITCH_ACCEL = 0.11101  # [rad/s2] at full jet command

GRID = np.array([0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0])


def hats(aoa):
    """Piecewise linear basis in angle of attack, one column per grid node."""
    b = np.zeros((len(aoa), len(GRID)))
    idx = np.clip(np.searchsorted(GRID, aoa) - 1, 0, len(GRID) - 2)
    lo, hi = GRID[idx], GRID[idx + 1]
    f = np.clip((aoa - lo) / (hi - lo), 0.0, 1.0)
    b[np.arange(len(aoa)), idx] = 1.0 - f
    b[np.arange(len(aoa)), idx + 1] = f
    return b


def load(path):
    cols = ("t aoa_act dynp elevator rcs_pitch p_rate mach altitude speed "
            "phase leg").split()
    out = {c: [] for c in cols}
    with open(path, newline="") as fh:
        for row in csv.DictReader(fh):
            try:
                vals = [float(row[c]) for c in cols[:9]]
            except (ValueError, TypeError, KeyError):
                continue
            for c, v in zip(cols[:9], vals):
                out[c].append(v)
            out["phase"].append((row.get("phase") or "").strip())
            out["leg"].append((row.get("leg") or "").strip())
    for c in cols[:9]:
        out[c] = np.array(out[c])
    return out


def elevator_position(t, cmd):
    """Integrate Orbiter's rate limited actuator over the recorded command."""
    pos = np.zeros_like(cmd)
    for i in range(1, len(cmd)):
        dt = t[i] - t[i - 1]
        if dt <= 0.0 or dt > 1.0:
            pos[i] = cmd[i]
            continue
        step = dt / ELEVATOR_DELAY
        d = cmd[i] - pos[i - 1]
        pos[i] = pos[i - 1] + math.copysign(min(abs(d), step), d)
    return pos


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else r"C:/Orbiter2024/deorb_flight_400km_overshoot.csv"
    d = load(path)
    t = d["t"]
    print("%s: %d samples, %.0f s" % (path.split("/")[-1], len(t), t[-1] - t[0]))

    pos = elevator_position(t, d["elevator"])

    # Central difference for the angular acceleration. Uneven steps are handled
    # by the two sided formula rather than assumed away.
    dt_f = np.r_[t[1:] - t[:-1], np.nan]
    dt_b = np.r_[np.nan, t[1:] - t[:-1]]
    w = d["p_rate"]
    acc = np.r_[np.nan, (w[2:] - w[:-2]), np.nan] / (dt_f + dt_b)

    q = d["dynp"]
    aoa = d["aoa_act"]
    ok = (np.isfinite(acc) & (q > 30.0) & (aoa > -5.0) & (aoa < 55.0) &
          (dt_f > 0.02) & (dt_f < 0.5) & (dt_b > 0.02) & (dt_b < 0.5) &
          np.array([p not in ("", "STANDBY", "ROLLOUT") for p in d["phase"]]))
    print("  usable: %d samples, q from %.0f to %.0f Pa, aoa %.0f to %.0f deg"
          % (ok.sum(), q[ok].min(), q[ok].max(), aoa[ok].min(), aoa[ok].max()))
    if ok.sum() < 500:
        print("  not enough to fit")
        return 1

    # Columns: aero moment per Pa on the aoa grid, elevator, jets, rot damping.
    A = np.hstack([hats(aoa[ok]) * q[ok][:, None],
                   pos[ok][:, None],
                   d["rcs_pitch"][ok][:, None],
                   -(w[ok] * q[ok])[:, None]])
    y = acc[ok]
    sol, *_ = np.linalg.lstsq(A, y, rcond=None)
    aero, k_e, t_rcs, damp = sol[:len(GRID)], sol[-3], sol[-2], sol[-1]
    resid = y - A @ sol
    print("  residual rms %.4f rad/s2 against a signal rms of %.4f"
          % (resid.std(), y.std()))

    print("\nthe two checks the fit did not get to choose")
    print("  jets, full command : %+.4f rad/s2 fitted, %+.4f measured in vacuum, %+.0f%%"
          % (t_rcs, RCS_PITCH_ACCEL, 100.0 * (abs(t_rcs) / RCS_PITCH_ACCEL - 1.0)))
    predicted_damp = CROSS_Y * ROT_DRAG_X / PMI_X / 14367.0
    print("  rot damping        : %+.3e fitted, %+.3e from SetRotDrag as a torque"
          % (damp, predicted_damp))

    print("\nelevator: %+.5f rad/s2 per unit at 1 Pa" % k_e)
    print("\nangle of attack against what it costs to hold it")
    print("  %5s %14s %14s %10s" % ("aoa", "aero rad/s2/Pa", "elevator need", "q for jets"))
    for g, a in zip(GRID, aero):
        need = -a / k_e if k_e != 0.0 else float("nan")
        # Dynamic pressure at which the jets alone cover what the elevator
        # cannot: |a| q = |k_e| q + T_rcs  ->  q = T_rcs / (|a| - |k_e|)
        gap = abs(a) - abs(k_e)
        qmax = abs(t_rcs) / gap if gap > 0.0 else float("inf")
        print("  %5.0f %14.3e %13.0f%% %10s"
              % (g, a, 100.0 * need, "no limit" if qmax == float("inf") else "%.0f Pa" % qmax))
    return 0


if __name__ == "__main__":
    sys.exit(main())
