# Project journal

What was measured, what was decided, and what turned out to be wrong. Written
so the project can be followed by reading rather than by reconstructing it from
`git log`.

Rules for keeping it. One entry per working day, appended at the end. Every
claim carries the number that supports it and the date it was measured. A thing
that was believed and then refuted stays in, with both halves - the whole reason
this file exists is that this project has twice re-derived something it had
already established, and once raised an alarm it then had to withdraw.

---

## 2026-08-24 - the skeleton, and the first flights

Thirteen commits, `2b9c88f` to `86c4e54`.

The three-layer split went in: a platform-independent core, an Orbiter adapter,
an MFD mode. The DeltaGlider aerodynamic profile was generated from the vessel's
own source rather than assumed, and verified in flight. Roll authority and the
effector handover threshold were measured rather than copied from Shuttle
values: `effector_handover_dynp = 7557 Pa`.

The reference drag profile, Kepler propagation and the entry footprint arrived
together, and the crossrange bound was immediately split from what targeting may
aim into - the theoretical figure and the usable one are not the same number and
conflating them promises range the vehicle cannot deliver.

First 3-DOF entry: a sign error, a wrong entry attitude, and tuning. Peak load
factor came down from **5.8 g to 2.8 g** after reading the vessel's own manual
instead of guessing. The reference profile was then derived from the vehicle
rather than drawn.

The terminal phase went in with TAEM, heading alignment and a landing, its
geometry derived rather than tabulated. Airspeed and ground speed were separated
and a wind model added. Runways began to be read from Orbiter's own base
configuration, both ends, and the approach selection over four candidates - two
thresholds by two cone sides - was written.

## 2026-08-26 - the vertical channel

Four commits, `984a70c` to `9ef3960`.

Entry mass became a limit the vehicle states rather than a number in the code,
with propellant dumped to meet it. One vertical path replaced two, and the
energy reference learned to say how much of itself is height - the split that
`referenceSplitAltitude` still computes.

Four kinematic faults in the vertical loop were fixed one at a time. The
attitude integral was made to stand on the angle, and the displays stopped
changing meaning between phases.

## 2026-08-27 - the flare, and the first self-review

Eleven commits, `df38c14` to `6e9ae1f`.

The flare took most of the day. Two thresholds that did not work were replaced
by holding a sink rate to the ground instead of freezing the attitude, then by a
two-stage sink ramped rather than stepped, then by ramping from what the vehicle
has to one metre per second at the ground.

**The wheel brakes were what threw the vehicle off the runway.** They now come
on at 100 m/s, the speed the vessel's manual gives for a reentry landing rather
than a runway circuit.

The glide slope began to be captured where the straight starts rather than where
the two reference curves touch, which removed a 329 m step at the flare. The
recorder learned to write the datum and the height the guidance actually
regulates - before that, two columns measured from different origins and
subtracting one from the other gave nonsense.

The S-turn's return was charged from the heading rather than from the name of
the leg, which ended an algebraic loop: the leg was chosen from a threshold that
contained it, so at the boundary it alternated every guidance cycle and handed
the lateral channel a full-amplitude bank reversal at ten hertz.

Two review passes followed. The first found **a units error worth 38 km** and
thirty smaller things; the second found an anti-windup fault, a geometry that is
refused rather than flown, and several names that lied.

The alignment turn's lever was measured instead of imported, and the vehicle
began flying the tangent.

## 2026-08-28 - pitch authority, the approach choice, and a large refutation

Sixteen commits, `52cd05a` to `fa9d880`.

**Pitch authority was measured and turned out to be a curve, not a limit.** The
holding dynamic pressure against angle of attack is non-monotonic with a minimum
near 20 degrees where the wing's lift coefficient peaks: 22658 Pa below 5
degrees, 5768 at 12.5, **2038 at 22.5**, and back up to 3898 at 42.5. The trough
is a barrier - an attitude beyond it can be holdable and still unreachable from
below. The 3-DOF model was made real enough to trust in the same commit.

The landing site became choosable, first from a file Orbiter still owns the data
for, then from the MFD itself.

Then the large one. **Choosing the approach during the entry was built,
measured, and refuted.** Four grid runs:

    choose at the handover, as before          mean   23.3  worst  135.4
    choose when the first candidate leaves
      the footprint                            mean  582.8  worst 2349.2
    choose from the first opportunity          mean 1028.3  worst 2458.8
    choose early, terminal allowance following
      the chosen turn                          mean  243.1  worst 2066.5

The cause was neither the timing nor the allowance: the entry measures its range
as a great circle to the threshold while the approach is a ground track around
the alignment cone, and those differ by up to **51 km**. The work was reverted
and the reasoning kept.

Three diagnostic runs made during that work were then withdrawn - `--range` is
in kilometres and they passed metres, so they simulated an entry 8.2 million
kilometres out. The grid scores stood because `sweep.py` passes the units
correctly; one number in the explanation did not, and it was wrong by a factor
of forty. A guard now refuses a range larger than the planet.

The time warp was found holding the time controls for a whole hand-flown flight,
because its environment variable had been left set from an earlier batch run
while the comment above it claimed a hand-flown session was untouched. It is now
gated on the render mode: `RENDER_NONE`, Orbiter's console mode, is the only way
there is nobody at the controls.

**Rolling at the rate the plan states was the largest single improvement so
far.** `max_bank_rate_dps` was applied by the entry guidance and ignored by the
terminal phase - 5.00 deg/s at the 95th percentile during the entry against
**885 deg/s** in the terminal. The alignment turn's exit lead is computed from
that same number, so it was sized from a rate the vehicle was never flown at.
Limiting the command made the prediction true: grid worst **143.8 to 84.5**.

The specification was written down: `doc/flight-plan-principles.md`, agreed with
the project owner. One plan for the whole flight, computed before the burn,
phases holding it rather than building it. The constraint set was settled -
3.0 g, a 3600 Pa dynamic pressure floor measured from the flight that showed it
binding, no thermal limit because Orbiter models no heating for this vehicle.
Sideslip was measured from the vessel's own aerodynamics and rejected: 45
degrees of slip buys an eighth of the speedbrake and costs half a g sideways.

The rework plan followed, and building it turned up a defect nobody had looked
for. **The entry saturates its profile scale at t=165 with 6693 km still to
fly**, spends half the flight there, and asks for 2.205 against a maximum of
1.800 - while the vehicle's own footprint says it can cover 6847 to 21364 km
against the 8200 required. Nothing states the lateral offset a plan permits at a
boundary, so the vehicle drifts inside an azimuth deadband and spends the whole
range authority before the S-turn has done anything.

The effort estimates in that plan were removed the same day. They were invented,
which is the same fault as inventing a gain.

Steps 1 to 4 of the rework then went in: the baseline pinned at **24.1 mean,
84.5 worst, byte-identical across runs**; mass, lift, wing load and the capture
flag added to both recorders; the constraints turned into signed margins, which
found that the aerodynamic table is indexed by angle of attack then Mach and
that comparing margins across pascals and load factors is meaningless; and the
`Boundary` and `FlightPlan` types with range-to-go as the independent variable.

## 2026-08-29 - the chains, and an alarm withdrawn

Five commits, `edafe83` to `2a7b283`.

The terminal chain was built backwards from wheel stop, which is the only end of
the flight whose state is known without reference to anything else.
`approachDetour` replaced the constant half-circle spiral: the four approaches
span **26884 m to 59653 m** of detour against a constant of 21046 m that is
below all of them, so it under-charges every approach rather than only the
extreme ones.

The test written for it was wrong and the code was right. Placing the vehicle
exactly on the extended centreline expecting a small turn gave 192 degrees: a
vehicle already lined up still has to reach a circle tangent to that centreline,
go round it and come back out.

The entry chain was kept as a sequence instead of collapsed to a scalar, and it
reproduces the reference to under a metre - crossrange **326289 m against
326289 m**. Two things came out of it that reading would not have given:

A single reversal at the midpoint velocity is the **maximum** crossrange
schedule, not the zero one. The offset accumulates the whole way and stays,
which is why the footprint uses that schedule to report reachable crossrange, so
no single reversal at any velocity arrives with nothing.

And the heading does **not** come back to zero at the terminal interface,
whatever the comment above `DragProfile::footprint` says. Measured: **-32.97
degrees**. `usableCrossrange` is what the deorbit solver accepts a burn against,
and it is the offset delivered by a schedule that arrives pointing thirty-three
degrees off - which is the grid worst case's 94 degrees of azimuth error seen
from its other end.

The planner became one free function callable from any state. A plan made at
7550 m/s and 93 km and a plan made at 400 m/s and 12 km agree to the metre about
every boundary they share.

Then the planner started running alongside the flight, reading nothing, and
falsified itself within one run. One real defect: the entry chain inherited the
profile's latched flight condition instead of setting it, so it evaluated drag
at the vehicle's present Mach all the way down the sweep and reported 1894 km.
Fixed by copying and re-setting, which is what `footprint` already does.

**And one alarm that had to be withdrawn.** The remaining 2101 km was reported
as a factor-of-five disagreement with the reference. It was not: `plan_to_go` is
the range to the NEXT boundary, and at the first sample that is the end of the
high-alpha braking. Printed properly the plan's entry interface sits at
**10709 km**, which is the reference's own nominal of 10682 plus the 14.1 km the
terminal chain consumes. The planner and the reference had agreed all along.

The user pointed out, not for the first time on this project, that the speed of
sound is not a constant. `sim3dof` and `ProfileReport` divide by the sea-level
value while the Orbiter adapter takes `GetMachNumber()`, so the harness and the
simulator read different rows of the same aerodynamic table for the same state -
about Mach 22 against Mach 27 at the entry interface. Recorded as an open
defect; the harness is the instrument the whole method depends on.

Still open at the end of the day: the terminal boundaries carry no speed;
touchdown and wheel stop are one metre apart; and the braking boundary carries
2888 km of crossrange because nothing asks for a target and the schedule
defaults to the full reach.
