# DeltaGlider aerodynamic data: where it comes from and how it was checked

## Source, not measurement

DeltaGlider ships as an SDK sample with full source, so its aerodynamic
coefficients are not something to estimate by flying and timing. They are
literal tables and formulas in `Orbitersdk/samples/DeltaGlider/DeltaGlider.cpp`,
evaluated by the same Orbiter core that flies the vessel:

- `VLiftCoeff` (line 107): lift coefficient piecewise linear in angle of attack,
  profile drag `0.015 + 0.4 sin^2(alpha)`, plus `oapiGetInducedDrag(cl, 1.5, 0.7)`
  and `oapiGetWaveDrag(M, 0.75, 1.0, 1.1, 0.04)`.
- `HLiftCoeff` (line 132): the fin. At zero sideslip it produces no lift, but its
  profile and wave drag still act on the vehicle.
- `CreateAirfoil3` (lines 1052 and 1055): wing area 90 m2 and fin area 15 m2.
  The profile references everything to the wing area and folds the fin drag in
  as `cd_fin * 15 / 90`.
- `DeltaGlider.h`: `DYNP_MAX = 300 kPa` and `WINGLOAD_MAX = 16 kN/m2`, the
  vessel's own damage limits, used as the structural envelope.

`tools/gen_deltaglider_profile.py` reproduces those formulas and emits
`config/vehicles/DeltaGlider.cfg`. The profile is regenerable and diffable, not
transcribed by hand.

## Checking the transcription against the running simulator

Reading the source is a claim about what Orbiter computes. The claim is checked
by `AeroCheck` in the adapter, which logs Orbiter's own `GetLift()` and
`GetDrag()` next to the profile prediction for the same Mach and angle of
attack, every 0.25 s.

To reproduce:

1. `touch <ORBITER>\Config\DeorbMFD\aerocheck.enable`
2. `Orbiter_ng.exe -s "DeorbMFD Tests\DG aero check"`
3. Read `<ORBITER>\deorb_aerocheck_DeltaGlider.csv`

The scenario places a Delta-glider at 40 km and Mach 3.8 and runs
`scripts/aerocheck.lua`, which points the vessel prograde on RCS so sideslip is
near zero, then releases the attitude hold and walks the elevator to sweep the
trim angle of attack while the vehicle descends through the transonic region.

## Result, run of 2026-08-24

679 samples with sideslip under 2 degrees and dynamic pressure over 100 Pa,
covering Mach 0.26 to 3.82 and angle of attack -3.5 to +9.7 degrees.

| Quantity | Max absolute error | Mean error |
| --- | --- | --- |
| Lift coefficient | 1.2e-4 | +1e-6 |
| Drag coefficient | 2.4e-3 (4.5 % relative) | -8.6e-4 |

Lift agrees to within numerical noise, which confirms the `VLiftCoeff` table,
the reference area and the sign conventions.

Drag agrees to a few per cent, with the profile consistently predicting
**slightly more** drag than Orbiter produces. The residual does not track Mach,
so it is not the wave drag term. The most likely explanation is that `GetDrag()`
returns the magnitude of the summed drag vector while the profile adds the wing
and fin drag as scalars; the two airfoils see slightly different local airflow,
so the vector sum is a little shorter.

The error direction is the harmless one. Drag-profile guidance closes the loop
on measured drag, so the table is used for prediction and feedforward only, and
a prediction that is 1 to 4 % pessimistic costs a little range margin rather
than an overshoot.

## Two findings worth keeping

- An angle-of-attack table that starts at zero is wrong for this vessel. The
  first run showed the Delta-glider trims at -2 to -5 degrees in cruising
  flight, where the table clamped and reported lift the vessel was not
  producing. The grid now runs from -10 degrees.
- `NAVMODE.KILLROT` actively cancels the rotation an elevator sweep is trying to
  produce. Release the attitude hold before commanding control surfaces, or the
  sweep silently does nothing and the data all sits at trim.

## Still not measured

Everything marked CANDIDATE in the profile: entry angle of attack, bank angle
and bank rate limits, and the whole terminal area geometry. Those are design
choices and control authority questions, not vessel constants, and they stay
placeholders until the harness has flown and scored them.

---

# Roll authority and effector handover

## Why this had to be measured

`max_bank_rate_dps` is a promise that the vehicle can follow the commanded
roll. The bank magnitude loop and the bank sign loop both depend on it, and
copying a Shuttle number into a 15-tonne glider would be exactly the mistake
the release principles warn about.

Two effectors produce roll, and the point where authority passes from one to
the other is vehicle-specific.

## RCS, derived from source

`DeltaGlider.cpp:1023-1028` creates the bank thruster groups: two thrusters per
direction at x = +-6 m, each `MAX_RCS_THRUST` = 2500 N. Roll torque is therefore
2 * 2500 * 6 = **30 000 N m**.

`SetPMI(_V(15.5, 22.1, 7.7))` at `DeltaGlider.cpp:891` gives the roll inertia as
mass * 7.7 m2. At the 15 470 kg entry mass measured in the check runs that is
119 000 kg m2, so RCS alone produces **14.4 deg/s2**.

## Ailerons, measured

`scripts/rollcheck.lua` steps the ailerons through alternating deflections while
the vehicle descends across four decades of dynamic pressure. Alternating rather
than ramping matters: each reversal gives a clean step response from a known
roll rate.

The analysis keeps only samples where the roll rate is still under 8 deg/s.
Above that the `SetRotDrag` damping term dominates and the measured acceleration
says more about damping than about control power. In this run the vehicle
reached 252 deg/s of roll rate, which is what the unfiltered data was full of.

46 clean step samples give **2.84e-3 deg/s2 per Pa** at full aileron
(quartiles 2.14e-3 to 3.52e-3), which converts to **5.9 N m/Pa**.

Deriving the same number from `DeltaGlider.cpp:1058-1059` (two ailerons, area
0.3 m2, dCl 1.7, arm 7.5 m) gives 7.65 N m/Pa, 30 per cent higher. The gap is
the 1 second actuator delay in the same `CreateControlSurface3` call: the
surface is still travelling when the step response happens. The measured value
is the authority the autopilot actually gets, so that is the one in the profile.

## Handover

Full aileron matches the RCS bank torque at

    30 000 / 5.9 = 5 085 Pa

Below that dynamic pressure roll is an RCS job, above it an aileron one. This is
`effector_handover_dynp` in the profile, and it is a measured crossover rather
than a threshold borrowed from another vehicle.

## What this says about the bank rate limit

Authority is not the constraint anywhere in the entry envelope. On RCS alone the
vehicle reaches 5 deg/s in 0.35 s with no aerodynamic help at all, and the check
run showed it will happily roll at 250 deg/s.

So `max_bank_rate_dps` is not a vehicle limit. It is a smoothness choice, and it
belongs in the cost function the harness optimises against, alongside RCS
propellant used and bank oscillation amplitude. It stays CANDIDATE.
