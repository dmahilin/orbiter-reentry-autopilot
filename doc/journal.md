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

## 2026-08-29, later - the approach, and three refutations of my own reasoning

The plan tool, `deorb_plan`, was built so the plan could be read before it
steers, and its first reading raised a factor-of-five alarm that turned out to
be a misread column: `plan_to_go` is the range to the NEXT boundary, and at the
first sample that is the end of the braking. The plan's entry interface sits at
10709 km, which is the reference's own nominal of 10682 plus the 14.1 km the
terminal chain consumes. Planner and reference had agreed all along.

The energy split was lifted out of `TaemTerminal` so a boundary can state a
speed rather than the same 180 m/s at every one. Corridor entry 4333 m and
183.8 m/s, slope capture 1201 m and 156.6, shallow 503 m and 151.3.

Then the approach itself, which took three attempts and three corrections.

**The final straight.** The project owner proposed reaching the glide slope
significantly earlier, perhaps twenty kilometres out. Lengthening the straight
from 14098 m to 17098 m took the grid from 24.1 / 84.5 to 90.1 / 2334.4 and was
reverted. The trace says why: the vehicle is 7588 m ABOVE the reference at
25.97 km while descending at exactly the reference angle, then dives to -61.0
degrees and overshoots 2729 m below. A longer straight gives that dive more room
rather than removing its cause. The margin moved into the profile as
`final_straight_margin` on the way, which is where it belonged anyway.

**Matching an angle is not being on a trajectory.** I had called the vehicle "on
the glide slope at 25 km" when it was on the right SLOPE and 7.5 km above the
LINE. The project owner corrected it: being on a trajectory is zero deviation
normal to it, and moving along it is that plus the velocity vector tangent.

**The vertical bandwidth.** The lateral channel derives its bandwidth from a
requirement - the offset gone by the flare - and holds the centreline to metres.
The vertical channel derives its from `sqrt(allowance / sizingError)`, which is a
statement about force: how hard to pull, and nothing about when to start.
Porting the lateral derivation across flew the trajectory much better - interface
miss 159.0 to 66.3 km, crossrange 174.7 to 24.1 - and broke the load factor,
3.96 g against 3.0. Refused three times, on three different diagnoses.

The first diagnosis was that the clamp guarded the wrong quantity, and that was
true: `aoaForVerticalAccel` bounded the LIFT at n m g while the limit is stated
on the total aerodynamic load, drag included. Fixed.

The second was that three branches assign the attitude directly and bypass that
function entirely - the BACKSIDE floor, the recovery floor, and the flare's zero.
The bound now sits at the one point every branch has passed through.
**That alone took the grid from 24.0 to 20.3**, the best mean of the project:
enforcing a limit is usually a cost, and here it was a fifteen per cent gain,
because the branches ignoring it were commanding attitudes the vehicle could not
hold. At 43516 Pa the BACKSIDE floor asked for five degrees against a measured
pitch authority near 16546 Pa at that attitude, and the vehicle flew 0.95.

The third diagnosis was mine and it was wrong. I claimed the load limit and
flight were incompatible at 43516 Pa. The project owner corrected it
immediately: a load factor is CHOSEN, not suffered. At high dynamic pressure a
small attitude gives a large load - three g at about 1.2 degrees, level flight at
0.4 - so the vehicle flies there perfectly well and simply cannot pull hard.

**What was actually missing.** Not bandwidth. A bound that starts the pull-out
early: the excess sink over the reference has to be arrestable in the height
remaining, `(hdot - hdot_ref)^2 <= 2 a dh`. Same correction as the S-turn exit,
in the other axis - bound the manoeuvre by where it will end. And the project
owner's second point, that an asymptote may converge and still arrive late, gives
the other side: the descent also has a floor, the height remaining over the time
remaining. The two are compatible exactly when `dh <= 2 a R^2 / V^2`, which at
the Habana numbers is 74.6 km against 7588 m needed - the requirement was never
against physics.

**And a caution that applies to all of it.** The project owner: only a few
segments of this flight are in equilibrium and most of it is a transient, so
steady-state formulas must be used carefully. The capture bound had `a` as the
design allowance, a constant, where it should be what the vehicle can actually
pull at the current dynamic pressure - `q S CLmax / m - g`, whichever is smaller.
Corrected. The instantaneous value is used deliberately: dynamic pressure rises
on a descent, so a bound computed now is tighter than the one that will be
available, and erring toward pulling early is the point.

Both bounds are inert on the grid: on all 36 cases the steepest approach is
-19.6 degrees and TOO STEEP never appears. Correct by construction, unproven
until a case that needs them exists - which means Habana in Orbiter.

Grid at the end of the day: 36 cases, 0 failures, mean **20.3**, worst 84.5,
130 tests.

## 2026-08-29, evening - the flight that landed, and the constant that decided it

The first fully automatic flight from orbit to wheel stop at Habana. It was
produced by removing one term, and the term was then put back.

The discussion started from the project owner's reading of a failed approach:
the cone was chosen wrong, the vehicle had too much energy for a straight-in
approach, and the transition to the terminal phase happened in the wrong place
geographically. All three were right, and the measurements are these.

**The approach.** From the actual handover position the four candidates cost
3342 m, 3245 m, 55790 m and 51818 m of detour around the cone. The selector took
the cheapest - 3342 m, straight in - while carrying the largest energy surplus of
the flight. Its cost function counts range positively, so shorter is better; when
energy is in surplus, shorter is worse.

**The handover.** It is computed by asking the entry's drag profile what altitude
it will have at 700 m/s - 34703 m on that flight, and the vehicle arrived at
31897, a good prediction - and then inverting the LANDING GLIDE SLOPE to turn
that altitude into a range. On arrival the terminal phase grades the vehicle
against `referenceSplitAltitude`, which at that range says 18661 m. One range
maps to 34703 m on the curve that chose it and 18661 m on the curve that judges
it. **The 29.5 km energy surplus was created by the definition of the boundary,
not by the flight.**

**The constant.** `consumedRangeFrom` subtracts pi times the mean spiral radius,
21046 m, to convert the terminal ground track into the straight line the entry
measures. The idea is right and the number is not. The chosen approach needed
3342 m, so 17.7 km too much came off and the handover fired at 76.3 km where
94.0 was available.

And 76.3 km was not survivable. Landing from there needed an average
lift-to-drag of 1.35; this glider's worst, at zero attitude with full brake, is
1.33. **The approach was lost by two per cent before the terminal phase ever
received it.** Best glide, for the record, is 6.86 at 3.0 degrees - and the same
lift coefficient of 0.206 is reached twice, at 3 and at 51 degrees, because the
wing's coefficient rises to 1.0 at twenty and falls again.

**The experiment.** Removing the subtraction entirely was predicted, before
flying, to move the handover to about 97.3 km and to raise the required
lift-to-drag to 1.47 - worse-sounding and better, because 1.47 against a floor
of 1.33 is ten per cent of margin where 1.35 was one and a half.

Flown, it came out at 98.0 km and 1.71, and it landed:

    handover                   76.3 km -> 98.0 km
    height error there        +13236 m -> +10241 m
    lift-to-drag needed           1.35 -> 1.71   (floor 1.33)
    steepest dive              -61.1 deg -> -24.0 deg
    overshoot below the path   -2776 m -> -408 m
    peak load factor             4.38 g -> 2.80 g
    touchdown                did not land -> +572 m, 1 m off centre, 1.04 m/s

The aim point is 554 m, so the touchdown missed it by eighteen metres. And the
S-turn ran for the first time on this site - 440 samples, bank to 48 degrees,
crossrange out to 29.9 km and back - because at 98 km there was finally room for
it. On the two earlier Habana flights it never fired at all.

**And it was reverted**, because on the dispersion grid the same change costs
everything: mean 20.3 to 114.6. Those cases arrive near the energy they need and
twenty-one kilometres of extra range is as harmful to them as its absence was
here. Zero is a constant too. The real detour is already computed by
`plan::approachDetour` and reading it is step 9.

Also today: the load factor bound was applied to every branch of the attitude
command rather than only those passing through `aoaForVerticalAccel`, which took
the grid from 24.0 to 20.3 - the best mean of the project, and a gain from
enforcing a limit rather than a cost. The descent gained two bounds it did not
have, an arrest condition and an arrival deadline, both inert on the grid and
unproven until a case needs them. And a claim of mine that the load limit and
flight were incompatible at 43 kPa was wrong and was corrected by the project
owner: a load factor is chosen, not suffered.

## 2026-08-29 - what actually decides the S-turn

The bad grid case from step 9 was traced. At 11.08 km from the runway, tracking
167 m from the centreline, the leg re-entered S-TURN, the vehicle turned away,
and it landed 14 km short and 10 km off. Four things were measured and only two
of them turned out to be faults.

**The surplus that fires the manoeuvre is priced against a constant.** The
reference is `referenceAltitude(predicted) + approachSpeed^2/2g` - the glide path
height, plus a fixed kinetic head at the speed the vehicle will have at the
threshold. It therefore says nothing about what speed is right at 11 km or at 76.
Being high and being fast are added together and the second is compared against a
number that describes only the runway threshold. The same file already contains
the honest version, `referenceSplitAltitude`, which splits the same total energy
into height and speed at the reference dynamic pressure and so gives a consistent
pair at every range. The tracking loop uses it. The gate that authorises the most
expensive manoeuvre in the phase does not.

**Only one of the two cheap instruments is ever asked.** At both S-turn firings
the speedbrake stood at 1.00 and the spiral radius trim at exactly 0, radius on
its nominal 6049 m. The brake was full out for 85.4 per cent of the terminal
phase. So the band was not lying about the brake - it genuinely had nothing left
- but the trim, which is TM-104744's own energy lever on the cone, was never
touched.

**The manoeuvre has no proportionality.** The second S-turn closed +1039 m of
surplus and carried on to -1868 m of deficit in fifty seconds, and it did it by
lengthening the predicted path from 5904 m to 8798 m rather than by losing
energy. The exit condition asks whether the surplus is gone; it does not ask
whether the cheap instruments could now finish the job.

Two things checked and found NOT to be faults, recorded so they are not
re-investigated:

The predictor picks the correct tangent. Verified numerically over both cone
sides and three vehicle positions: the tangency point the code selects gives a
heading error of 0.00 degrees against the direction of travel around the circle,
and the other one gives 180 degrees. The direction of travel is already carried
in the sign of `sweep` through `hacSide_`.

The cone is not missing from the predicted range. During ACQUIRE the prediction
equals the straight line to the threshold in 95.2 per cent of cycles, but the
vehicle was within 8.3 degrees of the extended centreline in the median case, and
for a vehicle on the axis the tangent to the circle IS the axis. On HAC TURN the
cone appears with a mean excess of 20835 m, which is what it is worth.

One real gap remains in that code with no instance in this recording. When
`arcSweep` goes negative the predictor returns the straight line and reports no
turn. Across 1190 such cycles here the overshoot never exceeded 21.9 degrees, so
the answer was right. A vehicle far enough off to the side would overshoot by
much more, and the honest answer there is not a 320 degree circuit - that costs
12.5 km of height against about 11 available - but that the cone is on the wrong
side, which is the approach selection's job and not the predictor's.

**The rule that comes out of this**, stated by the project owner: the surplus is
not to be compared against a band proportional to range, which shrinks to nothing
exactly where the vehicle is most vulnerable, but against what the cheap
instruments can still absorb - the speedbrake at its remaining travel and the
spiral trim at its remaining travel. And it is one predicate evaluated every
cycle from handover until the S-turn is left, used at both ends: enter when the
cheap instruments cannot take the residue, leave the moment they can, with the
cost of the return to the tangent charged into the residue. A separate exit
condition is then not needed, because it is the same test with the sign reversed.

## 2026-08-29, later - the harness changes hands

The 3-DOF model is withdrawn. The decision is the project owner's and the
grounds are that it integrates a point mass through air whose speed of sound is
a constant, which makes every Mach number in it wrong on a flight that is
hypersonic for most of its length. What made the decision possible rather than
merely desirable is that Orbiter turned out to be fast enough, and finding that
out cost three of my own claims.

**Claim one, refuted: that Orbiter does not deliver the acceleration it is
asked for.** It delivers it exactly. Measured with a wall clock column added to
the recorder for the purpose: at an acceleration of 100, the simulation advanced
100.00 seconds per real second between 40 and 80 km, and 100.02 between 20 and
40. I had inferred a shortfall from the integration step instead of measuring
time, which is the same mistake as reading a rate out of a quantity that is only
half of the product that makes it.

**Claim two, refuted: that Orbiter's step is coarser than the 3-DOF's.** It is
three to ten times finer. The step is the acceleration divided by the frame
rate, and headless the frame rate is about 3000 above 20 km and about 10000
below, so at an acceleration of 100 the step is 0.032 s high up and 0.0098 s
low down, against the 3-DOF's 0.1 s.

**Claim three, refuted: that the ceiling of ten on the upper entry was
measured.** What was measured was the owner flying that phase by hand at ten
with a graphics client running. Ten at sixty frames is a 0.167 s step; ten
headless at three thousand frames is 0.003 s. The number that was carried over
is the one that does not transfer, and the ceiling was mine and unjustified.
It is replaced by a schedule on the STEP, from which the acceleration is
derived, which is also what the Orbiter manual's own warning is about: high
accelerations hurt "because the intervals between time frames become too large
to allow precise integration".

**And a fact from the technical reference that settles why the step is the whole
story in the atmosphere.** Section 4.2: "we assume that any additional forces a0
(thrust, atmospheric drag, etc.) are constant between tn and tn+1". Orbiter's
high-order integrators refine gravity only. Aerodynamic force is frozen across
the frame, so in air the trajectory is first order in the frame interval
whatever integrator is selected.

With the step scheduled rather than the multiplier, a complete flight - entry
interface to the phase machine's end - runs in **117 seconds of wall clock for
2334 seconds of simulation**, at a step of 0.026 s. A 36 case grid is about
seventy minutes against the 3-DOF's six, with six degrees of freedom, real
effectors and Orbiter's own atmosphere.

Per integration step the 3-DOF was never fast anyway: 2724 steps a second
against Orbiter's 1409, a factor of 1.9, and it bought that by integrating with
a step eleven times coarser.

### Two flights of the same scenario, and what they showed

Flown headless at a 0.026 s step and rendered at real time with the owner
setting the acceleration. Both undershot. Neither failure was the step: the
median step in the rendered flight was 0.0229 s, close to the headless 0.0259.

The rendered flight held attitude perfectly - 40.0 commanded, 40.0 held - and
undershot 615 km with a peak load of 2.6 g. The headless one lost attitude
control, reached 26.9 g at 96 degrees of angle of attack, and its range began to
GROW; it ended 1024 km out. Same guidance, same step, different outcome, and
that difference is not yet explained.

**Where the range went, measured.** The rendered flight covered 10765 km of
ground track and closed only 10191 km of range. The difference is 575 km, and
the azimuth error alone accounts for 575 km of it. The headless flight: 12231 km
flown, 9782 km closed, 2449 km lost, 2452 km of it to azimuth. In both cases
every metre of the shortfall is path flown sideways.

The mechanism is the lateral channel, which has no schedule: the vehicle entered
954 km off the approach plane and the bank-sign law corrected that to 932 km on
the OTHER side, a swing of 1886 km, then spent the rest of the entry flying back
at 30 to 57 degrees to the target. At 57 degrees only 54 per cent of the ground
speed closes range. A regulator with a direction and no stopping condition is
half a controller, and the owner's phrasing is the right one: it is effectively
the absence of control.

**And a second, independent saturation.** From Mach 14.3 the bank command is
zero - wings level, all the lift there is - and the drag still exceeds the
reference, by +0.40 at Mach 12.6, +0.97 at 9.9, +1.39 at 8.4, +1.87 at 7.0. The
median bank magnitude while dragging too much is exactly 0.0 degrees. The
vehicle had nothing left. The other lever, angle of attack, is held at 40 by
`entry_aoa_end_mach = 8.0`, so there are about 390 seconds during which the bank
channel is saturated and the attitude is locked by configuration. The owner's
reading is that plasma is gone well before Mach 8; the number may still be
right, but it carries no justification at all where the 40 degrees beside it
carries twelve lines of one.

The mass was 11858 kg against a computed limit of 13110. That limit is derived
from whether the pitch effectors can hold the scheduled attitude, not from
whether the bank channel can hold the drag profile, so it does not guard this.

### Two defects found that have nothing to do with guidance

**The scenario cannot name its own target.** Both flights were flown to Habana
while the scenario is called "Entry to the Shuttle Landing Facility". The cause
is `Config/DeorbMFD/site.json`, a persisted choice written by the MFD, which
silently beats the scenario. It did not cause the undershoot - Habana and the
SLF are only 57 km apart in range from that entry point, against 615 km of
shortfall - but the two sites are 661 km apart on the ground, so most of the
954 km of entry crossrange is this and not dispersion. It breaks release
principle 3 outright: load the shipped scenario, press one key, and the vehicle
flies to wherever the last session went.

**bank_cmd and bank_act were the same quantity in opposite conventions.**
Correlation -0.9979 between them, +0.9979 against the negated column, signs
disagreeing in 100 per cent of 11059 samples. The loop is healthy - bank_err has
mean and median +0.00 - because command.bank takes no part in flying: the
attitude is built from command.attitudeNose and command.attitudeUp, and nothing
forced the published number to share Orbiter's convention. Never a flight
defect, only a recording that could not be read, and now recorded negated.
One thing the negation does not explain and which stays open: 47.4 degrees
commanded against 52.5 held, so the vehicle sits about ten per cent past its
command.

### Method

A skill now exists at `.claude/skills/orbiter-headless/` because `Orbiter_ng.exe`
is not headless by itself - it renders whenever a graphics client is left in
`Orbiter_NG.cfg`, and the first measurement of the day was 0.7 seconds of
simulation in 93 seconds of wall clock with a window on screen.

Three times today I called something a defect that was not one, and each time
the check was cheap: the predictor picks the correct tangent, the cone is not
missing from the predicted range, and 1447 samples below 20 km were not
"impossible" - they were a brick falling, which is what a scenario with no
autopilot engaged does.

## 2026-08-30 - the capture zone

The day the project got its destination. Talked through with the owner from
first principles, no code until the end.

The TAEM handover point is not a point. It is a ZONE: the set of states -
position, height, speed, heading - from which the terminal machinery can land
the vehicle. A property of the runway and the vehicle, not of the flight. We
named it the capture zone and built it up limit by limit, each one measured or
sourced, drawn and inspected in Chrome at every step:

First from two hand-carried slopes - rightly called crude. Then from the
approach selector's own evaluate(), so the map cannot disagree with the code
that flies. Then cut by the pressure limits: the 3600 Pa controllability floor
caps the window top at every speed (at 700 m/s nothing above 31.5 km is
controllable), and the 300 kPa structural ceiling barely matters - at 700 m/s
at sea level the vehicle sits at 300.06 kPa, exactly ON its damage limit, which
is why the zone reached the ground and why an operational ceiling with margin
is now an open question for the owner. Then the heading: a state pointing away
from the cone must pay for the turn, and the fitting is the common tangent of
two ORIENTED circles - the turn circle at this speed's radius and the alignment
cone. Drawn for one case: turning right cost 116.6 km, turning left 183.2 km,
which is why both directions are always evaluated. The turn's own displacement
- several radii - is why the tangent is not the one from the vehicle's point.

The circularity the owner spotted - the zone needs a heading, the heading needs
an aim point - dissolves without iteration: every candidate cell is evaluated
with its own heading, the great-circle bearing from the vehicle AT that cell.

From the real failed-deorbit state at 100 km (18.18 N, 175.19 E, 7472 m/s) the
zone chose an aim 51 km west, 102 km north of the runway: window 5.9-31.5 km of
height, 117.3 km of path, and the whole route - 10383 km - exists for the first
time as one curve with a justified destination, drawn pannable and zoomable
down to the runway. The height profile shows the next defect in advance: the
entry reference delivers 700 m/s at about 37 km, above the window top. The
descent does not yet aim at the window. That is the work.

Decisions taken by the owner: the blind two-reversal schedule is dead (flown,
it chose a 1515 km excursion and wrecked both long entries); the lateral
channel becomes a weave of half-width A around the line to the aim point, sign
flipping at the edges - position feedback, A = 50 km CANDIDATE, to be fixed by
flights at 30/50/100; handover fires on zone membership, the range OR dies; the
S-turn is withdrawn for now; heading, load factor in turns and the S-turn stay
OUT of the zone until further notice.

Also today: every plan boundary carries a position at last, the MFD grew a
ROUTE page, and the requirement plus the step-by-step implementation plan with
its validation numbers went into doc/capture-zone-plan.md.

## 2026-08-30, later - the zone in code, and what flying it found

Implemented the capture-zone plan step by step. Nine steps, each with a gate,
each gate measured rather than argued.

The geometry went in first and reproduced every number the owner had reviewed as
a drawing - the two fitting paths broken into arc, tangent and cone, the four
pressure bands, the zone extent at four speeds, the window at the aim cell - on
the first run of the tests. Costs, measured rather than assumed: one membership
test 6.3 us, so it runs every cycle; a full 301x301 aim search 574 ms, so it
does not, and it is a plan-time call made once.

Three things the drawings could not have shown, all found by measuring:

THE WIDEST WINDOW IS A RIDGE, not a point. It lies where the corridor's reach
equals what the pressure floor allows, which is a curve of constant track, and
from the real 100 km state the eight widest cells differ by 16 m of window out
of 25618 while lying 150 km apart along it. Taking the maximum takes whichever
the scan reached first. The aim now takes the NEAREST of the windows that match
the widest to within a tolerance, which is stable where the bare maximum is not:
at 1, 5 and 10 per cent the aim moves 9 km and its heading 0.1 degrees.

THE PLAN WAS DRAWING A LINE TO SOMEWHERE ELSE. Boundary positions were laid out
along the runway centreline extended backwards for the whole length of the
entry. Over a hundred kilometres that is a fair description of an approach; over
ten thousand it put the entry interface in the South Atlantic at 51.9 S 27.0 W
while the vehicle was over the Pacific at 18.2 N 175.2 E. Above the aim the plan
now runs back along the great circle from the vehicle to the aim, which puts the
entry interface 25 km from where the vehicle actually is.

THE ENTRY WAS BYPASSING ITS OWN HANDOVER. Found by flying the gate, not by
reading the code. DragProfile::phaseForVelocity returned Phase::Taem below the
interface speed; the guidance adopted it, the autopilot copied it, and
isEntryPhase(Taem) is false - so the entry branch was skipped and the terminal
strategy ran directly, without handover() ever being asked again and without
terminal_->reset() ever running. Invisible for as long as handover() fired at
the same speed. The moment the handover was gated on the zone the two disagreed
and the label won: on the forty kilometre entry the window shut at t=120.8 s and
the vehicle was in TAEM by t=124.8 with handover() answering false throughout.

A reference profile knows a speed and nothing about where the vehicle is. It is
in no position to say which phase the flight is in.

Flown, the same scenario before and after that one fix:

    landed +977 m along, +33 m off centreline    cost 7522.03
    landed +562 m along,  +2 m off centreline    cost  111.15

and the handover moved from 700 m/s with the window shut to 678 m/s with the
vehicle inside a window of 15293 to 31046 m - the entry going on flying until
the zone would have it, which is the whole point of the gate. Two metres off the
centreline is the best landing this project has recorded.

MEASURED AND OPEN, for the owner. The entry reference delivers 700 m/s at
37167 m of height while the window at the aim tops out at 31470 m: it arrives
5697 m ABOVE the ceiling of the zone it is supposed to end in. The plan says so
before a single flight, which is what the plan is for. The three candidate
levers - releasing the 40 degree attitude below Mach 8, retuning the profile's
ending, lowering the interface speed - are a decision about intent and not one
to take quietly.

ALSO MEASURED, and not yet acted on: the zone at a fixed slice speed charges the
WHOLE fitting turn at that speed. At 700 m/s the turn radius is 59.5 km, so
inside about 83 km of the runway no tangent exists at all and the window shuts -
while the real vehicle decelerates through the turn and fits it easily. That is
why the window shut at t=120.8 and reopened lower down. The gate still works,
because the entry simply keeps flying until the zone reopens, but the zone is
conservative near the field by exactly this assumption.

Two smaller defects fixed on the way. The approach report was flushed once
behind a boolean set at engage, so everything appended later - the approach
candidates, and the new handover-failsafe line - never reached the log at all;
it now flushes whatever is new. And the planner test fixture never set
approach_bank_limit, so the capture zone in the planner could not compute a turn
radius, answered nothing, and every planner test was quietly exercising the
fallback.

## 2026-08-31 - the reversal learns to lead, and the deorbit lands

The owner flew Habana by hand in the renderer, landed, and said the glider had
only just reached the glide slope on its lift-to-drag. The recording agreed: it
arrived at handover with a 19.7 km energy DEFICIT, never opened the speedbrake
once, and glided at 105-147 m/s from forty kilometres out.

Then the sharper observation, and it turned out to be the whole thing. Asked of
the corridor law: when the weave reaches +-A and you reverse, the trajectory
still has to turn round, and the offset keeps growing while it does - so does
the vehicle not overshoot?

MEASURED on that flight, corridor +-50 km. Four reversals, each commanded
exactly on the edge, and the vehicle then ran to 115.6, 220.0, 204.0 and
192.9 km. Overshoots of 65.6, 170.0, 154.0 and 142.9 km; the largest 4.4 times
the band it was supposed to be holding. The corridor width was not controlling
anything. The roll inertia was, and it is why every long entry has been
finishing at the width of the corridor rather than inside it.

The law now reverses on the PREDICTED excursion rather than the present one,
and the prediction contains no new constant: lateral acceleration is
D*(L/D)*sin(bank), the roll across takes 2*bank/rate, the vehicle drifts at
v sin(psi) throughout, and arresting the heading afterwards costs a further
v^2 sin^2(psi) over twice that acceleration. It switches at A minus that.

Flown, same scenario, headless:

    switching at the edge      landed  +203 m along,  +2 off   cost 1725.85
    switching on the prediction landed +593 m along,  +1 off   cost  118.70

Two sign errors were made getting there and both were caught by measuring rather
than by reasoning. The outward rate is the component of velocity along the
line's LEFT normal, which is MINUS v sin(heading - course); written without the
minus the law read a departing vehicle as a returning one and never led at all.
And the first edge-case test asserted a reversal at a guessed 30 km when the
predicted excursion was 7.3 km, so the true switch was at 42.7 - the test was
rewritten to assert the property and check that the switch and the published
lead agree, which is the thing worth pinning.

Four edge cases are now tests: leaving, returning (no lead, or the hunt starts),
vanishing air where the arrest term runs away and must be clamped to the
corridor, and the degenerate states - on the line, stopped, ninety degrees
across. One of them exposed that the high fast fixture the older tests use is
wings-level: at 5000 m/s and 70 km the vertical channel wants more lift than the
vehicle has, cos(bank) clamps at one, the commanded bank is exactly zero, and a
vehicle with no turn correctly gets no lead. The lead tests were moved onto a
state taken from the flight itself, 1451 m/s at 42 km where the flown bank was
31 degrees.

Also today, and the reason the deorbit could be flown at all: the headless
failures of Habana were never a guidance defect. The replan at the entry
interface searches the capture zone on the grid the zone was validated at, 301
cells, and that costs 574 ms - inside ONE frame, at a time acceleration of five
hundred. Measured: a single step of 303.5 s, across which the vehicle went from
93 km holding forty degrees to 56 km tumbling at 154.7. In flight the search now
uses 121 cells and the longest step is 105.6 s. The same flight with a graphics
client, where batch warp is off, had been reaching the runway all along.

And the terminal machinery: "on final" is a state now rather than a comparison
of lengths - the old test asked whether straight was shorter than round, which
is always true because the alignment IS the surcharge; the energy gate is off
the turn entry, because the arc is the absorber and refusing it when there is
surplus takes the instrument away exactly when it is wanted; and the acquisition
leg picks its tangent by checking both candidates instead of from a sign that
chose the touch point beyond the rollout.

## 2026-08-31, evening - the burn learns what capture costs

The owner flew the SLF deorbit in the renderer, watched it overfly the Cape and
land three thousand kilometres beyond, and asked the question that reframed the
whole manoeuvre: why does the solver compute an impulse that cannot brake the
vehicle on the first pass? Then the design, theirs: find the impulse such that
the vehicle, holding the agreed limits, arrives in the valid TAEM zone - an
energy approach. And the refusal rule, also theirs: an empty corridor refuses
the burn.

The old law never asked about capture. It bisected the burn until the interface
RANGE equalled the footprint's nominal - and a long range wants a shallow entry,
so it parked every solution against the guessed -0.5 degree wall. The SLF flight
got -0.53 degrees, perigee 88 km, and skipped.

THE CORRIDOR. Two walls, both physical. Capture: the shallowest perigee whose
single pass removes enough energy to bring the apoapsis down to the interface.
Load: the deepest perigee whose peak load stays inside the airframe's limit.
The pass energy comes from integrating drag along the unperturbed Kepler arc
through the sampled atmosphere - a model with no new constants, validated
against the one flown pass there is: it says that pass needed 6.5e5 J/kg to
capture and removed 6.1e5, which is exactly the skip that happened; it reads
1.42 times high against the measured apogee drop, and the factor-two margin
carries that. For the flight's own orbit the corridor came out 61.9 to 85.4 km,
within half a kilometre of the python prototype at both walls.

FOUR MEASURED LESSONS ON THE WAY, all flown the same afternoon:

The site-ahead rejection must live in the perigee solve just as it lived in the
range sweep. Left out, the first ignition point produced a trajectory that
overflew the Cape at 242 km altitude, 305 km abeam, crossed the interface six
thousand kilometres beyond it flying away - and every remaining check passed,
because a great-circle range has no direction and the crossrange of a target
dead astern is the sine of 179 degrees. The vehicle flew the entry faithfully
to a runway behind it and landed in the southern Indian Ocean.

First-that-fits is wrong for this law. It was right when the burn size varied
and ranking cost propellant; the corridor burn is the same 96 m/s everywhere,
so ranking is free, and the earliest passing point sat on both window edges at
once - 16116 km of range, 2208 km of crossrange - and landed 224 km short and
213 off. Scored by crossrange and distance-from-nominal, the same orbit gives
9786 km and -1054, and lands at -104/-10.7.

The corridor MIDDLE beats the shallow quarter, and the energy argument lost to
a control argument. The middle removes thirteen times what capture needs, so a
shallower target - 79.5 km, five times capture - looked better on paper. Flown,
it was twenty times worse: -2074 km against -104, because a shallow pass grazes
thin air for longer and the vehicle porpoises through it. What the dive loses
in energy the graze loses in control.

And the two-day mystery of this scenario "not landing" was never guidance at
all: the harness deadline of 6000 s was cutting the run at t=6761 with the
vehicle at 174 km, still descending. Its own solver says interface at 7247 s.

WHERE IT STANDS: every scenario in the shipped set now lands. The deorbits
carry a systematic shortfall - about one per cent of the entry range, -104 km
on the long SLF flight, -10 km on Habana - that scales with the deep dive's
extra energy cost, is not yet charged to the range solve, and is the next
measured item.

Also measured today, from the owner's corridor question: at plasma speed the
+-50 km lateral corridor is unholdable by any law - it can arrest only 5.9
degrees of heading error at 7500 m/s, and the interface hands the entry more
than that by design. The reversal-lead law already does the physics maximum;
the fifty kilometre number simply is not the envelope at speed. Two candidate
answers await the owner: a speed-dependent width, or holding course-to-line
where the arrest distance exceeds the band.

### The guessed angle band had to be silenced, not merely outvoted

The corridor went in and one scenario still refused to engage: "Deorbit from
orbit to the SLF", from 200 km. The tally said 34 of 181 candidates were
rejected as "entry interface too shallow" and none survived.

From a 200 km orbit the ellipse down to a 75 km perigee crosses the interface at
about -0.44 degrees. It cannot be otherwise - the orbit is nearly circular, so
the ellipse is shallow - and the guessed -0.5 wall rejects the lot. The corridor
meanwhile calls that same trajectory captured with twice the margin, and the
measurement bears it out: at a 94 km perigee from 200 km the pass already
removes 1.8 times what capture needs, against 0.37 times from a 400 km orbit at
95 km. The same angle means different things from different orbits, which is
precisely why an angle was the wrong quantity to gate on.

So both bounds are silent while the corridor is in force. Each was a proxy for a
question the corridor answers exactly - shallow for "will it capture", steep for
"will it overload" - and leaving a guess in front of the measurement it stood in
for means the guess goes on deciding.

Both deorbit scenarios that reach the atmosphere late also had their harness
deadlines corrected, for the second time today and for the same reason: the
ignition point is thousands of seconds out and a 6000 s deadline cuts the run
before the entry starts.

### The roll integral could latch, and it held 41 degrees of bank for ten minutes

The owner asked a plain question about the deorbit burn: should the moment of
ignition not account for the vehicle having to reach the site by range. It
already does - it is the range lever and the only one, and on the flight in
question it aimed at 9786 km against a profile nominal of 9885 and hit its own
target inside one per cent. Checking that is what turned up the real fault, and
it was nowhere near the burn.

From Mach 6.7 down to handover the guidance commanded wings level and the
vehicle held 41.2 degrees of bank. Flat, for 4563 consecutive samples:

    bank_cmd  -0.0 deg     r_dem   -0.0002 rad/s^2
    bank_act -41.2 deg     aileron -0.001
    bank_err -41.18 deg median, whole range -41.64 to -39.94

Flatness is the clue. A dead controller, a wrong sign, a surface on its stop and
a trim equilibrium all predict different shapes, and this shape is a straight
line. At 4372 Pa the axis had 0.5035 rad/s^2 available and wn was 1.387 rad/s,
so the proportional term alone was asking for -1.366 rad/s^2. Nothing else in
the law can cancel that. The integral value that cancels it exactly is +0.512.

Why it never resolves is the whole fault. Outside the linear band the integral
is frozen rather than cleared, and cleared only where the command says a large
error is a slew in progress - a flag set in exactly one place, the deorbit burn.
In the atmosphere it is false, so out there the integral neither updates nor
clears. Frozen with the sign that OPPOSES the error it cancels the proportional
term, the loop demands nothing, the vehicle does not move, and the error can
never fall back inside the band where the integral would be free again. The
condition holds itself shut. Pitch and yaw were untouched throughout: their
errors were inside the band, so their integrals stayed live.

The cost was the flight. A quarter of the vertical lift is thrown away at 41
degrees of bank; the vehicle sank, measured drag sat at 2.6 m/s^2 against a
reference of 1.5, the range control saturated at its floor of 0.50 with 1417 km
still to fly, and the entry handed over 1720 km short of the runway on the
failsafe rather than in the capture zone.

The escape already existed one branch away. The saturation freeze in the same
function says in its own comment that unwinding is allowed even while saturated,
and has a sign test for it. The band freeze had no such door. It has one now:
out there the integral may unwind but not grow, and the product of the two signs
is the whole test, because an integral opposing the error walks towards zero on
error * dt and stops the instant it crosses.

Flown, same scenario, same seed:

    before   -666121 m along  +1540327 m off   cost 312544.75
    after        +595 m along       +31 m off  cost    437.52

After: |bank_err| median 0.02 degrees over 16963 entry samples, 7 of them above
fifteen degrees. Handover at 700 m/s and 94.6 km from the runway, inside the
capture zone, instead of at 595 m/s and 1720 km on the failsafe.

Two things this invalidates. The systematic deorbit shortfall recorded above as
"about one per cent of the entry range, scaling with the deep dive's extra
energy cost" was measured on flights that all contained this latch, so the
attribution to the dive is unsupported and the whole item goes back to being
unmeasured. And the earlier claim in this session that a 50 995 m lateral miss
was the +-50 km corridor showing through was two numbers that happened to match,
which the owner said at the time and was right about.

The recording could not answer any of this on its own. The roll loop published
its demand and nothing else - no authority, no integrator state, no measured
rate - while pitch has had all three since the day a pitch problem needed
diagnosing. That gap is why this took a flight and an afternoon instead of one
line of a file, and it is closed: r_avail, r_int and r_rate are now columns.

### The corridor could not be held, and holding it was hiding two other faults

The lateral state had never been recorded. It was drawn on the MFD and written
to no file, so the loop that decides where the vehicle ends up across its track
left no trace at all. The first recording that contained it settled the question
in one line: over one entry the vehicle was inside its stated +-50 km corridor
for 5.6 per cent of the samples, its median offset from the line was 239 km and
its worst 369, a reversal was "pending" for 97.1 per cent of the flight, and
three reversals were taken in the whole descent.

The width decided nothing. What set the amplitude was how fast the vehicle can
turn. And that was not merely useless: where the weave happens to be when the
energy runs out IS the lateral miss, so the same scenario flown twice gave +31 m
and +46 km. The non-determinism that had been blamed on everything else was this.

The owner chose the crossover over a speed-dependent width. The position law now
flies only while the predicted excursion FITS in the corridor; above that the
azimuth law flies, a deadband on the heading error scheduled on speed, which is
a quantity this vehicle can hold. No constant was added: the test is the
excursion against the corridor, both already computed for the reversal lead. The
clamp that stood there before, lead = min(lead, corridor), was this same
comparison used to hide the answer instead of act on it.

Six of the seven shipped scenarios then landed ON the strip, every one within two
metres of the centreline. And with the flight path straight, two faults that the
wandering had been covering became visible.

THE FIRST: the position law discarded the S-turn. The corridor is the shortest
path to the aim line; an S-turn floor is the range loop saying the track must be
LONGER. The position law never read that floor. On the Habana deorbit - the one
case in the set that arrives long rather than short - the profile scale sat on
its ceiling of 1.80 for the whole equilibrium glide against a range error of
+524 km, so maximum drag was already spent and the S-turn was the only lever
left; it was commanded, a floor up to 45 degrees non-zero in 65.7 per cent of
the entry, and 36.3 per cent of those samples ran under the position law and
threw it away. Habana went from -77361 m along and -75817 across to -21373 and
+6051, and the set's mean cost from 3384 to 795.

THE SECOND: the burn's ranking priced range against the wrong denominator. The
score was crossrange over its bound plus range error over the WHOLE footprint
span. For Habana that span was 14105 km, so aiming at 10652 km and taking a
point at 8859 - 1793 km short of its own aim - scored 0.127, against 0.134 for
320 km of crossrange out of a 2383 km bound. The burn traded eighteen hundred
kilometres of range to save three hundred of crossrange, which is backwards:
crossrange is woven out for a little track, while range short of nominal has to
be burned off against the profile ceiling, and that ceiling is a wall. Each side
of the nominal is now divided by its own distance to the edge, because the
footprint is not symmetric about the nominal and the two directions do not cost
the same. The same miss then scores 0.519.

WHAT THIS ANSWERS. The owner's question was whether the moment of ignition ought
to account for the vehicle having to reach the site by range. It does, and it is
the only lever for range - but it was pricing that range against a number several
times larger than the room the direction actually had, so it was accounting for
it and getting it wrong. That is the honest form of the answer.

WHAT IT WITHDRAWS. The claim made earlier the same day that the corridor's deep
perigee costs range is unsupported: it was inferred from flights carrying the
roll latch, entry loads peak at 2.41 g against a 3.0 limit so depth is not
costing load either, and the case has not been re-measured since.

### Seven of seven, on the strip

The first clean sheet under the definition of "landed" introduced the same day -
touchdown ON the runway, not merely a flight that reached the rollout phase.

    Deorbit 400 km -> Habana    +772 m along   +1 off   cost  138.23
    Deorbit 400 km -> SLF       +534 m         -1 off   cost  315.18
    Deorbit orbit -> SLF        +561 m         +0 off   cost 1070.35
    Entry -> SLF                +541 m         +2 off   cost  111.22
    Entry from 40 km            +540 m         +3 off   cost 2041.74
    S-turn                      +536 m         +2 off   cost  105.98
    Terminal area               +379 m         -0 off   cost  114.96

    7 of 7 on the strip, mean cost 556.81, worst 2041.74

Where the day started, on the same seven: the worst case handed over 1720 km
from the runway, and the two flights of the identical scenario that could be
compared landed 52 km and 666 km short.

Four faults, each measured rather than argued:

1. The attitude integral could latch outside its own linear band, and did - 41.2
   degrees of bank held flat for 2415 s against a wings-level command.
2. The lateral channel had no telemetry at all, so the loop that decides where
   the vehicle ends up across its track could not be read back from any flight.
3. The +-50 km corridor cannot be held at entry speed. The vehicle was inside it
   for 5.6 per cent of one entry and wandered to 369 km either side, and where
   that slow weave happened to be when the energy ran out WAS the lateral miss.
4. The burn priced range against the whole footprint span, so 1793 km of range
   scored less than 320 km of crossrange and it traded the first away for the
   second.

TWO COSTS ARE STILL HIGH with the touchdown position perfect - 1070 on the
200 km deorbit and 2042 on the forty kilometre entry - so those are paying for
sink rate, ground speed or heading at the moment of touchdown rather than for
where they touched down. That is the next thing to look at.

STILL OPEN. A non-finite vehicle state appeared twice on Habana and has not been
explained. The log has the terminal phase resetting with the vehicle 6227 km
from the runway at 75 km and Mach 20 immediately before it, but both call sites
of that reset require a ground speed under 700 m/s and the vehicle was near
6000, so either the reset followed the NaN - every comparison against a NaN is
false, and the guard conditions would then not read as intended - or the log
line is emitted later than the call that produced it. The recording cannot tell
those apart and the mechanism is not going to be guessed at. The effectors now
refuse to write anything non-finite to the vessel and say so in the log, which
turns a lost flight into a named fault, but it does not close the case.

## 2026-09-01 - The route tracker banked away from every arc

Reported from a rendered flight at 9711 s of simulation: the MFD showed a route
leaving the vehicle in a left turn towards a threshold 380 km to the left
(`cross -380 km`), and the autopilot held a right bank.

Cause, and it is a sign, not a gain. The plan and the vehicle use opposite
conventions and the tracker did not convert between them:

- in `plan`, `direction = +1` is anticlockwise, which is a turn to the LEFT;
- in the vehicle, a positive bank is right wing down, which turns RIGHT.

`RouteTracker` built the feed-forward as `atan(curvature * v^2 / g)` with the
curvature in the plan's sense, so an arc turning left was flown with a right
bank of exactly the magnitude the arc needed. The cross-track term then fought
it and lost, because the feed forward takes its share of the bank limit first.

Straight legs were untouched: a line has zero curvature, so only the cross-track
correction acts there and its sign was always right. That is why the final
approach looked correct while everything above it did not, and it is the answer
to the owner's question - the vehicle held the landing straight because on a
straight this fault does not exist.

The unit test `AnArcNeedsBankEvenWhenItIsFlownExactly` asserted the positive
value and so agreed with the inverted tracker. Both corrected together. A test
written from the same misunderstanding as the code confirms the misunderstanding
and nothing else.

## 2026-09-01 - The planner subtracted the size of the planet from its energy

The owner asked how the same flight can have too much energy at one moment and
not enough a little later, and answered his own question: the energy is computed
wrongly. It was, in two places in one function, and both were off by one planet.

`RouteBuilder::candidates` takes an altitude - Orbiter's `GetAltitude`, straight
through `Autopilot::updateRoute` - and read it as a radius from the centre:

    const double energy = (altitude - planet_.meanRadius - elevation_) + v*v/2g;
    const double radius = altitude > 0.0 ? altitude : planet_.meanRadius;

The energy line therefore reported about MINUS 6357 km of available energy. Every
band position the planner has published below the terminal interface was the
Earth's mean radius divided by the band width. Reproduced from the recording of
this date at t = 9711 s: computed -72.005 against -72.006 recorded, to three
decimals. The vehicle's real shortfall at that instant was 1.02 band widths.

The radius line handed an altitude to the drag profile, which asks gravity for
mu/r^2. At 12.7 km that is 2 486 262 m/s^2 against 9.781, a factor of 254 184.
The reference drag follows gravity, the range integral of V/D collapses, and the
entry band came back [0, 0] at every speed above the interface. That is why no
route was ever admissible up there, and why the recorded band positions read
-400 131 at Mach 7 and -1 737 612 at Mach 3.

Corrected, the entry band is a measurement: [387, 1393] km of ground track at
Mach 9, [215, 774] at Mach 7, [50, 182] at Mach 4.

The test suite agreed with the fault. `altitudeFor` in RouteBuilderTests is
commented "altitude above the mean radius" and returned `kRadius + that`, so
every test handed the builder a radius and the builder read a radius. Both sides
corrected together, and `entryRangeBand` now takes an altitude like `build()`
next to it, so no caller can mix the two again.

NEXT, and not yet fixed: with the band real, the route LENGTH is now the refusal.
Measured on the corrected code, placed in the middle of its own band on the
centreline: 8491 km of route at Mach 9, 4927 at Mach 7, 1440 at Mach 4, 602 at
Mach 2. The cause is the turn radius, which goes as v^2: at 30 degrees of bank it
is 1304 km at Mach 9, 258 km at Mach 4, 64 km at Mach 2. A first arc of 791 km
radius sweeping 308 degrees is not a route. The arc-tangent-arc geometry has a
speed above which it means nothing, and finding that speed is what the owner's
instruction to move the TAEM moment is really about.

## 2026-09-01 - The TAEM interface is Mach 4, and it is one number

Owner's instruction. `taem_velocity = 700.0` m/s is gone from the tree - the
config, the guidance parameters, both planners, the harness and the tests - and
`taem_mach = 4.0` replaces it.

It also replaces `entry_aoa_hold_mach` in that field's second job. The route used
to take command at Mach 9 while the drag profile ran on to 700 m/s, which is
Mach 2.3: two handovers 6.7 Mach apart, neither of them the interface. Now one
number says where the drag profile stops and the route starts, and
`entry_aoa_hold_mach = 9.0` keeps only the job it was written for - the Mach
above which forty degrees is thermal protection and the speedbrake is forbidden.

`DragProfile::taemSpeed()` is the one conversion from the Mach to a speed, at sea
level sound speed, for the same reason `machAt` uses it: the deorbit planner asks
in vacuum where there is no flight condition to read.

Measured consequence, from the corrected route builder: the entry band at Mach 7
and 30 km falls from [215, 774] km of ground track to [144, 517] km, because the
entry now stops higher and has less deceleration left to spend on track.

OPEN, and flagged in PlannerTests: the two runway ends used to come round
opposite sides of the alignment cone and now come round the same side. The zone
is built where the entry ends and the entry now ends 660 m/s faster, so the
geometry legitimately moved - but whether the sides collapsing is honest or is
the zone losing its discrimination at the new interface has not been checked.

## 2026-09-01 - The vehicle circled because the plan was reopened every frame

Reported: the vehicle rolls back and forth continuously and never flies straight,
while the plan on the MFD does not change.

Both halves are true. The record shows the route length falling smoothly and the
join fixed at 6.5 km - one plan - while the feed-forward bank sits on plus or
minus thirty degrees and reverses about every five seconds for the whole descent.
`rt_rem` equals `rt_len` in every sample, so the vehicle never advances along the
route at all.

The cause is `if (!route_.admissible) routeChosen_ = false;`, which reopened the
discrete choices - end, side, first turn direction - on EVERY cycle. Near the
approach axis the two mirror-image candidates, the same route turning left and
turning right, have almost exactly the same length, so the argmin alternated
between them frame to frame. The plan looked unchanged because a mirror image of
equal length draws the same picture and reports the same track; only the sign of
the commanded bank flipped, and the vehicle rolled with it and flew a circle.

The owner's rule that a plan must keep being sought while none closes still
stands. It now runs on a 15 s clock, and a challenger must beat the standing plan
by 0.25 of band position to replace it. Equal merit no longer trades places.

Found in the same function: `energyHeight` subtracted the planet's mean radius
from `state.altitude`, which is a height. The same fault RouteBuilder carried,
in the loop that trims attitude and speedbrake.

## 2026-09-01 - A plan is never replaced by a worse one, and there is one after the burn

Two rules from the owner, both from watching the same flight.

First: a vehicle holding a straight final under an energy shortfall was replanned
onto a circle. Whatever plan is standing, a challenger must be BETTER to take its
place; different is not better. Two locks and a one-sided comparison now:

- the final approach is closed to replanning - once the vehicle is on the last
  leg, or nearer the threshold than kJoinFloor, there is nothing left to choose
  between and every candidate the builder can still produce has to fly out past
  the vehicle and come back, which is exactly where the circle came from;
- otherwise an admissible route replaces an inadmissible one, because closing
  the band is not a matter of degree, and anything else must beat the standing
  plan by kRechooseMargin. A bad plan held beats two bad plans traded: trading
  them reverses the bank.

Second: `buildPlan` is now called the instant the burn completes. The comment
above that function has claimed the call since the capture-zone design went in
and it was never written, so between the burn and about 90 km the only plan in
existence was the one made at engagement, from orbit, before the trajectory the
burn creates existed. The warp schedule holds x1 through the burn, so the quiet
frame guard is satisfied by construction there; it is kept anyway, because a
guard that is only correct while a schedule elsewhere stays as it is now is not
a guard.

STILL OPEN: there is no straight-in candidate. Inside kJoinFloor = 6.5 km the
builder cannot produce any route that simply flies the remaining distance to the
threshold, so the locks above prevent the vehicle being sent round a circle but
do not give it the plan it should have.

## 2026-09-01 - The scenario's site changed the label and not the target

Every scenario flew to Habana whatever it asked for. The scenario request itself
worked: `ReadStatus` reads `TARGET`, the shipped files carry it, and
`System::requestSite` logged "the scenario asks for site 'Cape Canaveral' - this
outranks site.json".

What it did not do was tell the autopilot. `requestSite` called `refreshSites`
and `selectRequestedRunway`; neither of those calls `setTarget`. `applyRunway`
does, and it was not called. So the name on the MFD changed and the vehicle went
on flying to whatever site.json had applied at startup.

In Orbiter.log, loading a scenario that asks for Cape Canaveral: "flying to Cape
Canaveral" at 13.287, and at 18.420 the deorbit solver was handed
`--target 22.9787 -82.4275`, which is Habana. Both lines were there the whole
time.

## 2026-09-01 - Five faults from a hand-flown descent

Reported by the owner after flying the descent rendered, and all five confirmed
from the recording and the source before anything was changed.

**The plan is now built when the burn is SOLVED**, from the interface state the
solution states, rather than only from the orbit at engagement and again at
burn-out. The burn-end call stays: it replans from the trajectory the burn
actually produced.

**And it is visible from there.** The plan closed at burn-out and sat untouched
for 2252 s, but `aimCrossTrack` and `aimCorridor` are written only in
`updateBankSign`, which is downstream of the Preentry return in
`DragProfileGuidance::update`. Everything that reads them concluded there was no
plan until 93.5 km. There was; only its instrumentation was missing.

**The zoom steps from what is on the glass.** `zoom()` re-derived a rung from
`rangeToGo` alone, which is not what `mapWidth` uses - that takes four times
rangeToGo or four times the distance to the aim, under a 20 km floor - so the
first press landed elsewhere on the ladder and one press back did not undo it.
The drawn width is now recorded where it is chosen.

**The join re-solve obeys the no-worse rule.** This is what broke an established
approach at t=9627.83: the vehicle was on an admissible route, on the straight,
tracking the slope; `resolveJoin` is restricted to the frozen side and turn,
found nothing admissible within them, fell to its nearest-miss branch which
stamps `admissible = false`, and the caller took it with no comparison - join
9539 to 6500 m, track 10.5 to 38.7 km, band +0.59 to -0.70. The rebuild that
could have undone it was locked out for another 14.5 s, because the two clocks
are 30:1 apart and only the slow one was guarded.

**The speedbrake position is made known rather than assumed.** `speedbrakeNotch_`
was a compile-time zero that nothing ever reconciled with the vehicle, so a brake
the pilot left extended stayed extended. On the first command of an engagement
the effectors now drive it shut, which is correct from any starting position
because retracting is idempotent at the stop, and `release()` clears the flag.

STILL OPEN, and the sixth thing reported: the owner dissipated a genuine energy
surplus by hand that the planner called impossible. The entry pricing branch in
RouteBuilder is unreachable - the route exists only below the terminal Mach and
`DragProfile::footprint` returns zero at or below the interface speed - so
`pricedAsEntry` is false on every route ever built (rt_ent = 0 in all 4791 routed
samples) and the only pricing that runs is the glide slope's, whose ceiling is a
fraction of a 20 degree glide. At t=9308 the vehicle carried 120 km of energy
height against a band top of 50 km, and landed.

## 2026-09-01 - The entry brakes to Mach 1; the route flies the endgame only

Owner's decision, after rejecting the integrated-route prototype: keep the
implemented machinery, but divide the labour where each half is honest. The
entry guidance integrates V/D over the real polar and knows how speed dies, so
IT does the braking - down to Mach 1, with the range solve aiming to arrive at
Mach 1 in a place the endgame can fly from. The route's frozen-radius geometry
is only a fair description of a subsonic vehicle, so it takes command at Mach 1,
where its circles are kilometres rather than hundreds of kilometres.

taem_mach: 4.0 -> 1.0. One number, and everything already hangs off it: the
bottom of the drag profile's integrals, the schedule blend, the route gate, the
harness scoring. The stretched attitude schedule passes through the authority
trough near twenty degrees, and the existing reachableAoa clamp caps it by the
measured pitch-authority table - checked before the change was made.

At Mach 1 the vehicle carries about 16 km of energy height; clean glide
stretches ~60 km, dirty ~20, so the arrival window the range solve aims into is
wide.

Also decided and NOT yet implemented, waiting on approval: pricing the route's
energy band per leg with the bank's cosine and the polar, instead of the flat
20-degree-slope formula.

## 2026-09-01 - The review of the day's work, and what it found

Adversarial review over the day's 22 commits: four finder lenses, every finding
verified by an independent refuter. Ten confirmed, none refuted. All fixed.

The four that break a flight:

1. The route had no leg for the final straight - the 6.5 km to the threshold
existed only as a scalar. One metre past the join-arc exit the tracker's
past-the-end fallback held the ARC's curvature with the cross-track pinned to
zero, and the terminal branch flies the tracker's bank to touchdown, so the
vehicle was commanded a standing turn through the whole final and the flare.
The straight is a real Line leg now; a line has no curvature, so the fallback
is benign and the tracker measures genuine cross-track on final.

2. route_.admissible was monotone: stamped at acceptance, and no writer could
ever clear it - the join re-solve was explicitly forbidden to. The 15 s
rechoose could never fire once a plan had ever been admissible, the no-worse
rules compared fresh candidates against a snapshot that did not decay, and
rt_adm recorded "admissible" for plans that had stopped closing. The energy
loop already prices the standing route at the current energy every cycle; its
verdict is now written back where every reader looks.

3. The interface was two boundaries: the guidance's handover converts taem_mach
at sea-level sound (340 m/s), while the route gate and the engage-time test
used Orbiter's true Mach - about 0.15 Mach apart at altitude, so the terminal
phase could take over while the route was still forbidden to command.
Autopilot::interfaceSpeed() is now the same conversion, used at every gate,
and the harness scoring gate converts the same way.

4. The speedbrake drive-shut sent both retract presses in one frame; the
DeltaGlider's airbrake reads its lever at the moment of each press, so the two
collapsed into one movement and the "known" position was wrong from the start.
One press per two seconds of sim time now, and the belief only says "shut"
after the last wait; the gear keeps being commanded meanwhile.

The rest: the drag reference is re-anchored to the attitude that SURVIVED the
authority clamp (it described the refused one, through the whole Mach 1-4
braking regime); the route's attitude passes through the same clamp at
delivery; the energy trim's upper end is the drag PEAK of the polar (~20 deg)
rather than the entry attitude - past the peak more attitude is LESS drag, so
the trim was reducing drag while claiming to burn a surplus; drawRoute restores
the text colour; DeorbMFD.log is written from the Orbiter root.

Known and left: pricedAsEntry is unreachable in flight now that routes exist
only below Mach 1 (kept for the tools and tests, and for the per-leg pricing
decision that awaits approval); the burn-end replan has no retry, but the
burn-solved plan and the entry anchor bracket it.

## 2026-09-02 - The review's smaller findings

The eight that were not flight-breaking, all confirmed against the code before
being touched.

`planRebuildPending_` could latch for the session. It is set every entry cycle
that wants the plan anchored and cleared only by the rebuild that consumes it,
so a flight that left the entry branch with it standing - handover on the same
frame that raised it, or a disengage in between - pinned the warp schedule at
x1 for the rest of the session, and a headless run crawled at real time from
there. Cleared now at the handover, at disengage and at reset.

The burn-end replan was fire-once: if that single frame was not quiet, the plan
that corrects for what the burn actually delivered was silently skipped. It now
asks for a quiet frame and is served on the first one, in Preentry, where
nothing is disturbed by planning.

The plan built when the burn is solved was priced for a vehicle still carrying
the propellant it is about to spend. The rocket equation with the engine's
exhaust velocity - now passed through setDeorbitBudget - is the whole
correction.

`RouteEnergy`'s band position for an entry-priced route was one minus the
builder's, so the published number read a surplus as a shortfall.

`Phase::Approach` was unreachable in flight: the transition that set it went
with the deleted HacTurn leg, so a normal descent stayed Phase::Taem from
handover to Rollout and everything keyed to Approach never fired - including
the rule that takes the route line off the MFD once the vehicle is on the glide
slope, which is the reason that rule exists.

The zoom seed fell back to the middle of the ladder when a key was pressed
before the map's first paint; it now asks the automatic rule what it would
draw.

`azimuth_deadband_low_velocity` was 1000 m/s, sized for an interface at 700 to
1360. With the interface at Mach 1 the fallback schedule stopped narrowing 660
m/s early. Moved to 340.

And the comment claiming the route is flown from Mach 9 now says what the code
does.

## 2026-09-02 - The touchdown stage gets its authority back

From the Edwards flight: the vehicle crossed the threshold at 13 m, 142 m/s,
zero cross-track, bank 0.1 deg - and 0.3 s later, the moment the route's
remaining length hit zero, the tracker commanded a saturated 40 degrees of bank
at 12 m. It rolled, staggered, and stopped 760 m off the centreline.

Two faults stacked. The tracker's past-the-end fallback computed a tangent only
for Arc legs; for the new final straight it kept the (1, 0) initialiser - due
east - so the cross rate was a fiction of the runway's compass heading, and at
Edwards 24 that fiction saturated the bank. And the terminal branch flew that
bank, because the route override knew only "not on the ground".

The owner's instruction: the flare-touchdown-rollout machinery was flown,
tuned and proven long before the route existed, and it must fly that stage.
ITerminal::inTouchdownStage() now says when the strategy has the vehicle for
touchdown - Flare and beyond - and the route's lateral channel ends there. The
fallback also carries the line's real geometry now, for whatever still reads it.

## 2026-09-02 - The runway is drawn as a runway

The map's only runway mark was a cross labelled RWY at the plan's last
boundary - the wheel-stop point, 2.3 km past the threshold - and no strip at
all. The route line honestly ends at the threshold, so on the glass it always
stopped visibly short of the "runway". On the Cape Canaveral flight of this
date the owner read exactly that as a broken plan and cycled the autopilot on
final to force a replan - which threw away an established route, because
engage() wipes the plan unconditionally. The chain was: display fault, pilot
correction, real fault.

The strip is now drawn to scale as its two edges, collapsing to one firm line
where the scale swallows the width, and the RWY label sits on the landing
threshold - the point the autopilot actually flies to.

Still open from the same flight, awaiting the owner's decision: what a
re-engage in flight should do with an established plan, and pricing the live
band by the remaining track instead of the whole route.

## 2026-09-02 - Edwards had no runway to see

The owner flew to Edwards and saw no strip on the ground. It was not a
rendering fault. In Orbiter's own `Config/Earth/Base/Edwards.cfg` the single
active RUNWAY block had END1, END2 and ILS1 live and everything else commented
out: WIDTH, NRWSEG, all nine RWSEG rows and RWTEX.

That is fatal in Orbiter, not merely cosmetic. `Runway::Activate()` in
Src/Orbiter/Baseobj.cpp accumulates vertices and indices in a single loop over
`nrwseg`, which the constructor initialises to zero. No NRWSEG line means zero
segments, which means zero vertices and zero triangles - the runway surface
does not exist as geometry. The RUNWAYLIGHTS block in the same file was intact
at WIDTH 91, and that is a separate class with its own parser, so the strip
lights burn at night over ground that is bare by day. ILS 110.1 was live too:
the instruments saw a runway the eyes could not.

Fixed by uncommenting WIDTH 91, NRWSEG 9, the nine RWSEG rows and RWTEX
Runway2 in that block, with the original kept as Edwards.cfg.backup-20260902.
ILS2 116.5 was left commented - it was not part of the fault.

Two things this measured that we did not know:

ObjectSize is a dead parameter. Base.cpp reads it into `objscale` at load and
never reads that variable again, so it does not limit how far away base objects
draw. It is not a suspect in any future "why can I not see it" question.

Our own parser reported `width 0 m` for Edwards in the log of 2026-09-01,
because [Runway.cpp](../core/src/nav/Runway.cpp) starts width at zero and
Orbiter's file had no WIDTH to find. Orbiter's own default is different - the
Runway constructor sets 10.0, and WIDTH is halved on read, so an absent WIDTH
means a 20 m strip there and a 0 m strip here. With Edwards fixed the two agree
at 91 m, but the divergence is real and will bite on any other base that omits
the line.

White Sands is the same disease by another route: all three of its RUNWAY
blocks carry an explicit `WIDTH 0` while their RUNWAYLIGHTS carry 91, 91 and
46. The geometry is built there and then collapsed to a line of no width. Left
alone for now - it is the owner's install and the owner's call.

## 2026-09-02 - The two decisions from the Cape Canaveral flight

Both made by the owner after the full diagnosis.

**A re-engagement keeps a route that is still good.** engage() wiped the route
unconditionally, so cycling the autopilot on the final turn threw away an
established approach and built a fresh one under the vehicle - which is what
actually happened, provoked by the map. The wipe now happens where its reason
happens: setRunway() clears the route when the RUNWAY changes, and engage()
keeps a valid, chosen route when the vehicle is below the interface and the
preferred end still matches.

**The live band is priced for the track that is left.** The build-time band is
for the whole route, so a vehicle that had flown part of it accrued a false
deficit of (1 - spendFraction) * tan(slope) = 0.255 m per metre flown, and both
amber flips of the flight were artefacts. RouteBuilder::glideBand() prices any
length with the same arithmetic as the build; the energy loop, the write-back,
the recorder and the MFD all see the remaining-track band now. Comparisons with
challengers stay consistent, because a challenger is built from the vehicle's
own position and its total IS its remainder.

## 2026-09-02 - The flare reads the distance along the route

From the flight of this date: the vehicle was flying its route perfectly - on
the tangent leg, zero cross-track - when the terminal's flare test read the
straight-line 4194 m to the threshold against its 4.2 km boundary and latched,
at 9794 m of altitude, because the route passes abeam the runway on its way to
the join. The touchdown-stage gate then handed the bank to the flare's
centreline law, which banked 31 degrees off the route toward the axis, and the
vehicle landed in a field twelve kilometres out.

The owner's rule: distances that sequence the approach are measured ALONG THE
ROUTE, not as the crow flies. The route tracker already measures the remaining
track leg by leg down to the threshold; the autopilot now hands that number to
the terminal every cycle, and the leg sequencing uses it whenever a route is
being flown. On the final straight the two distances agree to the metre, so
nothing changes where the old number was right; with no route the straight-line
predictor stands, because it is all there is.

Reproduced in the suite before fixing, at the owner's instruction: the
recording's own state - frame (-3172, -2743) m, 9794 m, 242.8 m/s, 58.3 deg
off the landing direction - latches the flare with the fix disabled and stays
Prefinal with it enabled. Both directions verified by running the suite both
ways.

## 2026-09-04 - The turning arcs are banked at the load ceiling

From the Atlantis flight: the vehicle was 25 km from the runway at Mach 1, on a
heading that could plainly have flown straight in, and the planner sent it round
a 53 km loop it had no energy for.

The cause was one number. Every arc was planned at kNominalBank, thirty degrees,
and at Mach 1 that is a turn circle of 18 km radius - with the runway 25 km away
no candidate could turn tightly enough to line up, so the tangent geometry
swung wide. At the load ceiling, 3 g and therefore 70.5 degrees, the same circle
is 3.7 km. Measured at the flight's own state after the change: the first arc
falls from 18.0 km of radius to 3.68 km and the route from 53 to 29.9 km.

The owner agreed this on 2026-09-01 - deep bank on the arcs that lose energy,
thirty degrees only on the last one, the one that rolls out on the landing
straight - and it was rolled back with the rejected integration prototype and
never re-applied. It is applied now, on both sides: the builder plans the
turning arc at the load ceiling, and RouteTracker's clamp follows the leg
instead of holding the operational forty degrees over the whole route, which
would have made a turn planned at the load ceiling unflyable.
