# Why the DeltaGlider cannot hold forty degrees, and where the limit really is

Measured 2026-08-27. Every number below comes from recorded flights, not from
the vessel source and not from a fit. The tools are `tools/aoa_limit.py` and
`tools/pitch_trim_measured.py`; the source-side cross-check is
`tools/pitch_trim.py`.

## The question

The entry schedule asks for forty degrees of angle of attack at hypersonic Mach,
because that is what puts the belly and its tiles between the plasma and the
cockpit. Repeatedly the vehicle failed to hold it: the nose fell away, sometimes
to fourteen degrees, and stayed there for the rest of the entry.

Three explanations were offered over the day and all three were guesses: a gain
that was too high, an integrator that had been capped, a mass that was too great.
The measurement below settles it and none of them is the answer.

## The method needs no aerodynamic constant

In trimmed flight the moments about the pitch axis balance. Whatever the pitch
jets are doing at that instant is exactly the part of the aerodynamic moment the
elevator could not reach. So write the jets' share as a coefficient per pascal,

    j(aoa) = T_rcs * jet_level / q            [rad/s2 per Pa]

and the attitude is lost where the jets reach full command:

    q_hold(aoa) = T_rcs / j(aoa)

`T_rcs` is the vacuum measurement from `RcsCheck`, which no aerodynamics could
have contaminated. Nothing else enters. In particular the elevator's
effectiveness does not, which matters because the figure the profile carries for
it is a lower bound corrupted by rotational damping - see below.

The only requirement is that the sample be trimmed and the elevator already on
its stop, and the recordings say the elevator is on its stop for essentially the
whole entry.

Selection: pitch rate under 0.004 rad/s and staying under it for 1.5 s either
side; dynamic pressure above 50 Pa; elevator level above 0.99; roll and yaw jets
under 0.05 so the pitch jets are not being borrowed for another axis; bank rate
under 1 deg/s. That leaves 41823 samples from five flights.

## What the recordings say

Two facts before the numbers, because they dispose of the guesses:

- **The elevator is on its stop in 98 per cent of samples above fifteen degrees
  of angle of attack.** It has no reserve at all up there.
- **The elevator and the jets push the same way in 98 per cent of the samples
  where the jets are doing anything.** They cooperate. Nothing is fighting
  anything, so the demand is real aerodynamics and not a loop arguing with
  itself.

Tracking error against dynamic pressure, over samples where the command was
above 35 degrees:

| q [Pa]      | mean error | worst   | jets  | demand / available |
| ----------- | ---------- | ------- | ----- | ------------------ |
| 50 - 500    | -0.01 deg  | -0.38   | 8 %   | 0.14               |
| 500 - 1500  | -0.02 deg  | -0.05   | 24 %  | 0.36               |
| 1500 - 3000 | -0.61 deg  | -23.16  | 68 %  | 0.84               |
| 3000 - 4500 | -5.15 deg  | -31.14  | 85 %  | 0.88               |

The loop is exact to a hundredth of a degree until the jets run out of command,
and then it is not. That is an authority limit, not a gain.

## The limit is a curve, and its minimum is not at the entry attitude

| aoa    | q_hold [Pa] | samples | 10th - 90th percentile |
| ------ | ----------- | ------- | ---------------------- |
| 2.5    | 22658       | 9173    | lower bound, see below |
| 7.5    | 16546       | 1687    | lower bound, see below |
| 12.5   | 5768        | 347     | 4643 - 16922           |
| 17.5   | 3823        | 2341    | 2776 - 4188            |
| 22.5   | **2038**    | 281     | 1985 - 2087            |
| 32.5   | 3017        | 570     | 2871 - 3155            |
| 37.5   | 3903        | 21541   | 3876 - 3908            |
| 42.5   | 3898        | 16630   | 3883 - 3908            |

The two rows below 12.5 degrees are measured a different and blunter way, and
they are LOWER BOUNDS rather than limits. The jet-share method needs the elevator
to be on its stop, and at small angles it is not, so it returned 48571 Pa at 7.5
degrees with a spread of 20 kPa to 777 kPa - which is not a measurement. What can
be said instead is what the vehicle has been SEEN to hold, over 76766 airborne
samples with the flown angle within a degree of the commanded one: 22658 Pa below
five degrees and 16546 Pa between five and ten. It was never asked for more
there, so the true limits are at least these.

Holding the 12.5 degree value below 12.5 instead was tried first and taken for
the conservative choice. It is not. It says the vehicle cannot hold three degrees
of angle of attack at approach dynamic pressure, and the approach is flown at 15
to 17 kPa. The 3-DOF model believes this table, so the flare stopped happening:
the nose fell away at 44 m and the vehicle went into the ground at 32 m/s with
the flight path angle still at -11.5 degrees. A limit that is too tight is not
safe, it is just wrong in the other direction.

The minimum sits where the wing's lift coefficient peaks. `VLiftCoeff` in the
vessel source has `CL = 1.0` at 20 degrees against `0.457` at 40, and the
nose-down moment follows the lift. Evaluating the vessel's own force model
independently (`tools/pitch_trim.py`) puts the peak elevator demand at the same
place, which is two methods agreeing on the shape.

**What this replaces was wrong in the middle.** `DragProfile::dynPressureLimitAt`
interpolated linearly from the entry attitude's figure UP to the structural limit
as the schedule bled the attitude off, on the reasoning that less angle of attack
means less moment to hold. At 22.5 degrees that permitted 132 kPa against a
measured 2038 Pa - sixty-four times too permissive, in the exact band the
schedule sweeps through on its way from forty degrees to ten.

## Consequences

**Entry mass.** The limit is what the maximum entry mass is derived from, because
the equilibrium glide needs `q = m (g - V^2/r) / (S Cl)`, proportional to mass.
Against the curve the limit falls from 17027 kg to **13110 kg**. On the flight of
2026-08-27 the vehicle arrived at the interface at 15425 kg and the propellant
dump shed 2315 kg to get under it, which is the first time that dump has had
anything to do.

**The trough is a barrier, not a soft spot.** A vehicle that reaches the
atmosphere already at forty degrees holds it. A vehicle asked to acquire forty
degrees from level flight in the same air cannot, because it has to pass through
twenty, and it stops there. `tests/Sim3dofTests.cpp` demonstrates both from the
shipped profile, differing in nothing but where the nose started:

```
start 40.0 deg at   2969 Pa, command 40.0  ->   39.99 deg at   2713 Pa
start  0.0 deg at   2969 Pa, command 40.0  ->   21.71 deg at   2266 Pa
```

This is why the entry attitude must be established in vacuum, and why an entry
that has once lost the attitude does not get it back while the pressure is up.
The flight of 2026-08-25 sat at fourteen degrees for the rest of the entry and
that is the explanation.

## The elevator figure in the profile is a lower bound

`elevator_pitch_torque_per_pa = 9.28` was measured by holding full deflection for
about three seconds at 5220 Pa. The vessel source gives a geometric 17.14 N m per
pascal (`CreateControlSurface3(AIRCTRL_ELEVATOR, area 1.4, dCl 1.7, ref z -7.2)`,
so `dCl * area * arm`). The ratio is 0.54.

Rotational damping accounts for exactly that. `SetRotDrag(_V(0.10, 0.13, 0.04))`
with `SetCrossSections` y = 186.9, read as a TORQUE of `w q S_y r` rather than as
the literal angular deceleration the API reference states, gives a first order
decay constant

    k = q S_y r / I = 5220 * 186.9 * 0.10 / (15.5 * 14400) = 0.438 per second

and `(1 - exp(-kT)) / (kT)` is 0.54 at `T = 3.1 s`. Read literally instead, the
same expression gives `k = 97562` per second - a time constant of ten
microseconds - and no control surface could ever have moved the vehicle at all.
So the torque reading is the right one, and `sim3dof` uses it.

The measured control figures on all three axes are therefore lower bounds, and
none of the conclusions above depends on them: `q_hold` is derived from the jets
alone.

## What is still not measured

- The aerodynamic pitching moment as a function of angle of attack, on its own.
  `sim3dof` derives it from `q_hold` by definition - at the limit the three
  moments sum to zero - which is exact at the limit and an interpolation away
  from it. `GetTorqueVector` and `GetAngularAcc` are both in `VesselAPI.h` and
  would measure it directly, with an elevator excitation to separate the terms.
- The curve below 12.5 degrees is bounded from below, not measured. The two rows
  there say what has been held, not what is holdable.
- Whether the curve moves with Mach. Every sample here is hypersonic or high
  supersonic, which is where the entry schedule needs it.

## The flare, and a force inversion that is not exact

Measured 2026-08-28, and it is the same class of fault as everything above: a
number the code believed about the vehicle, checked against the vehicle.

`aoaForVerticalAccel` turns a wanted vertical acceleration into an attitude by
inverting the force balance. Through the flare of the 400 km deorbit the vehicle
delivered, on 97 samples, **0.394 m/s2 less than it was asked for** - between a
sixth and a third of the whole command. Nothing was saturated and the attitude
loop was tracking its command to five thousandths of a degree; the inversion
itself is simply not exact against Orbiter.

Carried over the twelve seconds of the flare that is half a metre per second of
extra sink, and it was the whole of the 176 m the vehicle landed short of its aim
point. The vertical integral cannot remove it: sized on three periods of a loop
running at 0.136 rad/s it needs minutes, and the flare lasts seconds.

So the shortfall is measured in flight - the achieved vertical acceleration from
the sink rate, against the one that was commanded - filtered over two seconds,
bounded at 1 m/s2, and added to the feed-forward. Nothing needs to know why the
inversion is off. Three flights with it, against the one before:

| | before | after |
| --- | --- | --- |
| flare tracking | -0.36 m/s mean | +0.00, worst 0.02 |
| sink at touchdown | 1.86 m/s | 1.30, 1.31, 1.32 |
| glide slope below 1000 m | -1.3 m mean | -0.8 m, no failures |
| touchdown | 494 m | 837, 832, 830 m |

The estimator is applied on the final straight and in the flare and nowhere
else, and that boundary is measured rather than chosen. The fraction of samples
where the estimate sat on its own clamp:

    alignment turn    36 per cent, and 47 with a saturation gate added
    final straight    19 per cent
    flare below 30 m   0 per cent, reading -0.397 against an independent -0.394

Around the cone the bank, the reference and every bound are moving at once, and
a difference of a differentiated sink rate under those conditions is noise. On
the straight the vehicle is doing one thing and the estimate is quiet.
