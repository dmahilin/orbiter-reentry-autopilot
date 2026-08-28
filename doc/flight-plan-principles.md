# One plan for the whole flight

Agreed with the project owner on 2026-08-28. This is the specification the
guidance is being rebuilt against; it is not a description of what the code does
today.

## The principle

From the moment the vehicle is on orbit and the deorbit burn is being solved,
the ENTIRE trajectory is already known - every phase, every handover, every
state at every handover, and the energy at each of them.

Phases do not build the reference. They hold it.

## The chain

    coast to ignition
    the burn
    descent to the entry interface
    braking at forty degrees angle of attack
    the S-turn, if the plan calls for one
    entry into the energy corridor
    glide slope capture
    the steep glide slope
    transition to the shallow slope
    flare and touchdown
    braking on the wheels to a stop

For every boundary the plan states where the vehicle will be, at what height, at
what speed, on what heading, at what lateral offset, and with what energy.

## The rules

**Each phase aims at the next phase's handover point, not at the runway.** The
braking phase delivers the vehicle to the entry of the S-turn with the energy
the S-turn can absorb. This is where the present code fails: the entry drives at
the middle of the runway and then hands over a surplus with nowhere to put it.

**The next phase receives exactly the energy that was planned.** Not whatever
came out, and not on the promise of catching up later.

**Zero surplus is the target everywhere, not only at the boundaries.** There is
no wind, the atmosphere is known and tabulated from Orbiter itself, and the
vehicle is known. There is therefore no physical source of disagreement. Any
disagreement is an error in the calculation.

**An unmanageable surplus is the planner's fault, never the phase's.** If a
phase is handed energy it has nothing to spend, the phase is not at fault. The
calculation that let the vehicle arrive in that state is.

**The plan is not rebuilt in flight.** Replanning is for force majeure only - a
runway closed, weather that makes an approach unflyable. Orbiter has none of
these, so in practice the plan computed before ignition is the plan flown.

**No plan, no burn.** If the trajectory cannot be closed on orbit without
spending something from the concession list below, the MFD does not publish a
deorbit solution at all. It reports that the site is unreachable, and says which
constraint blocked it and by how much. A burn that only closes by conceding is
not a solution.

**Nothing from the terminal phase begins before the high-alpha braking is
finished.** No S-turn, no glide slope, no alignment geometry. While the vehicle
is at forty degrees in the plasma the only control it has is bank - magnitude
for range, sign for crossrange - and the plan must be closed by that alone.

## The constraints

Hard for the planner. A reference trajectory that touches one of these is
rejected, and the planner says which one and by how much rather than quietly
producing it.

| | value | where it comes from |
| --- | --- | --- |
| max dynamic pressure | 300 000 Pa | `DeltaGlider.h:138`, DYNP_MAX, the vessel's own damage limit |
| max wing load | +16 000 N/m2 | `DeltaGlider.h:134`, WINGLOAD_MAX |
| min wing load | -10 000 N/m2 | `DeltaGlider.h:135`, WINGLOAD_MIN |
| max load factor | 3.0 | chosen 2026-08-28; the scorer already assumed it |
| min load factor | -1.0 | chosen 2026-08-28; requires negative lift, see below |
| dynamic pressure holding 40 deg | 4030 Pa | measured; a CONTROLLABILITY limit, not a thermal one |
| min dynamic pressure | 3600 Pa | measured 2026-08-28, see below |
| bank | 90 deg, 40 deg below 30 km | |
| bank rate, planned | 5 deg/s | the vehicle is not flown at its limit in the nominal |
| touchdown | pitch 20.6 deg, bank 23.5 deg, sink 3.0 m/s | |

The dynamic pressure floor was set from the flight that showed it binding: the
Habana deorbit entered the terminal phase at 3611 Pa against a computed stall
floor of 3611 - a margin of exactly nothing - and the S-turn then asked for
forty-nine degrees of bank, which raises that floor as one over cosine. The
stated floor sits under the computed one and the higher always wins, so stating
it can only tighten the corridor.

The floor and the 40 deg ceiling never meet, and it is worth knowing why: forty
degrees is only flown hypersonically, where centrifugal relief makes lift nearly
free. Measured on the same flight, the high-alpha braking reached 2802 Pa
against the 4030 ceiling, and the floor was binding only below 1500 m/s. But the
floor in a steep bank reaches 4272 Pa, which is ABOVE the ceiling, so the
planner must check that the two do not overlap rather than assume it.

There is deliberately NO thermal constraint. Orbiter models no heating for this
vehicle, so there is no number to calibrate against and no consequence for
exceeding one. A switched-off parameter pretending to be a limit is worse than
no limit, and the depth of the high-alpha pass is already bounded by the 4030 Pa
controllability figure.

## The order of concessions

For EXECUTION only, and only when holding the plan has become impossible. The
planner may never spend any of it.

| | what is given up | how far |
| --- | --- | --- |
| 1 | overshoot along the runway | while the rollout still fits - 2880 m at Habana |
| 2 | comfort | the -1 g floor, bank rate, control activity |
| 3 | design margins below structural | 3 g against a wing that takes about 8 |
| 4 | reserve devices out of role | gear as an airbrake, with a limit that will be ours because the vehicle has none |
| 5 | **never** | structural limits, undershoot, leaving the paving, sink beyond the gear |

Undershoot and lateral miss are NOT accuracy and are not spendable: the
threshold is a cliff, and the paving at Habana is 21 m either side of where the
vehicle touched down. Only the long side is graded.

A concession must be announced in the MFD and the log with its size and reason.
And since there is no force majeure in this simulator, every concession spent is
a defect report against the planner.

## Not concessions

**Wall.** The speedbrake at high angle of attack, forbidden always. Deploying it
against the entry attitude breaks the pitch hold, and the code today permits it
at exactly the wrong moment: the brake is armed when the profile scale
saturates, which is when the vehicle is already holding forty degrees at the
edge of its authority.

**Nominal instrument.** The speedbrake subsonic and at low angle of attack. It
is part of the reference trajectory, planned as a schedule - the least that
delivers the required speed, not a symmetric bias, because every unit of planned
brake raises the energy the entry must deliver and narrows the corridor it can
arrive through. Measured on Habana: 0.00 on the alignment, 0.19 mean on the
final straight with peaks to 0.37.

**Nominal instrument.** The angle of attack on the approach, which is where the
real authority is. On the 20 degree slope the vehicle can hold anything from
8.4 degrees at best glide to 37 degrees with the brake fully out at zero alpha.
The slope sits near the middle of that and the final straight has energy
authority to spare - it is not a source of the problem, whatever an earlier
reading of one number suggested.

## Sideslip: measured and rejected

Read from the vehicle's own aerodynamics rather than flown: `HLiftCoeff` in
`DeltaGlider.cpp:132` with the fin airfoil of 15 m2 against the wing's 90, and
Orbiter's own induced drag formula.

| sideslip | drag increment | as a fraction of the speedbrake | side force at 13 kPa |
| --- | --- | --- | --- |
| 15 deg | 0.00059 | 1 % | 20 kN |
| 30 deg | 0.00236 | 5 % | 39 kN |
| 45 deg | 0.00531 | 12 % | 58 kN |

Against a vehicle weight of 129 kN. Forty-five degrees of slip - already beyond
controllable - buys an eighth of the speedbrake and costs nearly half a g
sideways to trim. Not worth having, and not in the list.

## Load factor, stated correctly

An accelerometer reads n = L/W: +1 in level flight, 0 at zero lift, and the path
acceleration is (n-1) g. These are not the same quantity and were confused once
in this project's own notes.

The code refuses negative lift outright, which is n >= 0, so the -1 g floor is
currently met with a whole g to spare - and is therefore not a concession that
could be spent. Making it one requires allowing negative lift, which is a
separate change agreed on 2026-08-28 and not yet made.

## The planner starts anywhere

Required now, not later. The plan must be computable from ANY state in the
chain, not only from a circular orbit at 400 km.

The immediate reason is that half the testing already starts elsewhere: the
harness generates states directly at the entry interface and never flies a burn
at all, and the short scenario begins at forty kilometres. A planner that only
answers the question "from this orbit, can I land" cannot be tested by either of
them, and a guidance law that can only be validated by a fifty minute flight
will not be validated often.

The deeper reason is that it makes the two things below the same piece of code.

## Replanning on the pilot's word - a later version

Force majeure includes the pilot deciding that the plan is no longer the best
one available. On some phases it must be possible to recompute the entire
trajectory from the present state to wheel stop, spending concessions if that is
what it takes, and if the result is better than the plan being flown, to adopt
it - but only on the pilot's approval, never automatically.

This is for the next iteration. What has to be built NOW is only the shape that
makes it possible later:

- The planner takes a state and produces a plan. It does not care whether that
  state is on orbit, at the entry interface, or on the alignment turn. This is
  the same requirement as the section above, which is why they are one change.
- A plan is comparable with another plan. "Better" has to be a number, and it is
  a human decision like the harness cost function is: it expresses intent, and
  an optimiser handed the wrong one returns exactly what it was asked for. It is
  NOT the harness's scoring function, which grades a flight that has already
  happened rather than one that has not.
- Two plans can be displayed side by side with their difference stated, because
  a pilot cannot approve what they cannot see.

The gate from the rules above - no plan, no burn - is then the same machinery
run at a different moment. Validating a burn on orbit and replanning at Mach 3
are one function called twice, and building them as two would guarantee they
disagree.

## Still open

- Bank rate: 5 deg/s planned, but the true capability has never been measured.
  One recording suggested about 29 deg/s and that is an observation, not a
  measurement.
- Whether the plan should check that it fits in the RCS propellant aboard.
  Deferred.
- What makes one plan better than another. Needed before replanning can be
  implemented, not before the planner can be.
