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
