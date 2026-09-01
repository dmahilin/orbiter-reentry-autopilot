# TAEM route rewrite: the horizontal path from Mach 9 to wheel stop

Agreed with the project owner on 2026-08-31, after the rendered Habana flight
in which the terminal phase commanded an alignment turn onto a circle the
vehicle could not hold, crossed the final approach axis twice in saturated
circles, and met the ground 17 km short. The owner's verdict: the current
leg machinery is to be replaced entirely, not patched further.

## The design

The horizontal route from TAEM start to touchdown is a single planned path
made of legs:

1. An arc onto the tangent line of the braking cone.
2. A straight along that tangent, toward the cone.
3. The cone turn, joining the final approach line.
4. The final straight, which IS the steep glide slope: it begins at the
   cone tangency point, `finalDistance` = 14098 m from the threshold at
   about 4.4 km of height, and the vehicle leaves it only at the flare.
5. The rollout.

Degenerate forms are ordinary candidates, not exceptions:

- Already on the tangent: leg 1 vanishes.
- Nearly on the axis and nearly aligned: legs 1-3 collapse into one arc
  joining the final line directly. The join may complete anywhere ON the
  steep slope below its top, but no closer than a stabilisation margin
  before the flare entry (2 km of straight before `flareStart`; CANDIDATE).

The candidate set is the one the capture zone already enumerates in
`core/plan`: two runway ends, two cones per end, two initial turn
directions per cone - eight routes through common tangents of oriented
circles, plus the degenerate direct joins.

## The cone is an energy device, and where it sits follows from that

Stated by the owner on 2026-08-31: the cones exist to BURN energy, not to
align into the glide slope - alignment is a by-product at the exit point.
Energy burns on three legs: the joining arc onto the tangent, the tangent,
and the cone arc, and all three are accounted. The wrap around the cone is
the main regulator - different tangents and cones give different arc
lengths - and the direct join is simply the shortest candidate. Selecting
a route IS deciding how much to burn.

The cone exit goes DIRECTLY onto the glide slope, with nothing between -
the owner's requirement, so that as few factors as possible touch the
energy suddenly. That fixes where the cone point sits: the seam is
seamless only where the cone's holdable speed equals the slope's own
reference speed. The cone caps at 223 m/s (bank 40 deg, R 6049 m); the
slope's constant reference dynamic pressure gives about 155 m/s TAS low
down, rising with altitude, and reaches 223 m/s near 5.6 km - which on a
20 degree slope is about 17.4 km from the threshold, against today's
14.098 km. And the radius is not sacred either - the owner's word. With the radius
free, the whole geometry closes around ONE designed constant:

  - chosen: the length of the final straight, D;
  - derived: the seam speed = the slope's reference speed at the height
    the slope has at D;
  - derived: the cone radius R = v_seam^2 / (g tan(bank_nominal)), the
    cone flown at the NOMINAL turn bank (about 30 deg) so the whole
    margin to the 40 deg limit belongs to the radius-holding loop;
  - covered: the faster upper cone, by the spiral gain already in the
    code - the radius grows with the turn remaining, a cone in the
    literal sense, narrow at the bottom and wide at the top.

Checked against today's numbers: at D = 14098 m the seam speed comes out
near 194 m/s and the radius near 6.6 km at 30 degrees nominal - the old
6049 m corresponds to a nominal bank of about 32 degrees, so the old
geometry was nearly self-consistent but held both numbers as independent
constants, and the seam tore whenever one moved. D itself is CANDIDATE,
to be measured by the harness.

## Lever assignment: the whole point of starting at Mach 9

Above Mach 9 the angle of attack is thermal protection, held at 40 degrees
(the owner's hard limit), and BANK serves the drag/range loop. Below Mach 9
the angle of attack is free, so the levers swap:

- angle of attack + speedbrake -> the vertical/energy channel;
- bank -> the route, entirely.

TAEM therefore begins at Mach 9. There is no separate handover event at
700 m/s any more; the route is flown continuously from Mach 9 to the
ground by one tracking law. The 700 m/s capture-zone membership check
remains as an assertion/report, not as a control transfer.

## Minimum radius is speed-dependent, so the route needs a speed profile

R_min = v^2 / (g tan(bank_limit)). At 40 degrees of bank:

    2700 m/s (Mach 9)   ~886 km
    1000 m/s            ~122 km
     500 m/s             ~30 km
     223 m/s            6.05 km  - the cone radius, holdable at last

The planner therefore carries a predicted speed along the route (the
approach plan already integrates the descent; reuse it) and gives each leg
the radius of the speed the vehicle will actually have there. The initial
arc at high Mach is nearly straight; the cone is flyable only near its
end. The planner iterates geometry -> length -> speed profile -> radii to
convergence (two or three passes suffice; verify in tests).

## Selection by energy: below the middle of the band

Each candidate route has a dissipation band: the least energy it can shed
(clean glide at best lift-to-drag) and the most (full speedbrake, heavy
attitude). A route is admissible when the energy to be shed lies inside
the band. Among admissible routes the owner chose: prefer the route whose
requirement sits BELOW the middle of its band - close to the clean side so
the brake has little to do, but with a guaranteed margin on both sides,
because the brake can absorb surplus and nothing can absorb deficit.

If no route is admissible: deficit on all - refuse loudly and fly the
shortest with a named warning (an energy delivery failure of the entry);
surplus beyond even the longest - out of scope for this version (the
S-turn question returns there; the zone height steering added on
2026-08-31 should make it rare).

## The route is priced in two pieces, joined at the terminal interface

Found by the owner on 2026-08-31 asking a question the first implementation
answered wrongly: Mach 7, thirty kilometres up, a hundred kilometres from
the runway - do we reach?

We do not, and not by a little. Mach 7 there is 2114 m/s, so the vehicle
carries 257.5 km of energy height, and the longest route the planner could
build was 137.6 km of track whose band topped out at 66 km. Short by a
factor of four.

But the answer exposed a bigger fault than the case. Priced by the glide
slope alone, EVERY state above roughly Mach 3 is refused - which is the
whole domain TAEM was just given. Measured against flown entries:

    Mach   height   range    energy   the glide slope prices
     9.0    53 km   860 km   493 km          313 km
     7.0    51 km   588 km   323 km          214 km
     5.0    45 km   345 km   180 km          126 km
     3.0    35 km   153 km    79 km           56 km

The real trajectory sheds about one and a half times what a 20 degree glide
would over the same ground, because it flies at forty degrees of attack high
in the atmosphere. The glide slope is simply the wrong model up there.

So the route is priced in two pieces, joined where this project already
joins these two machines - at taemVelocity:

  - ABOVE it, the drag profile's own footprint. minRange at the maximum
    profile scale, maxRange at the minimum: exactly what the entry can fly
    from this speed, and exactly the object the deorbit burn is accepted
    against, so the route and the burn cannot disagree.
  - BELOW it, the glide slope, as before.

The terminal piece has no freedom in it: the vehicle arrives at the start of
it on the reference by construction, so its energy is settled. All the
choosing happens above, where the profile scale is the lever and the route
length is what has to fit inside what that lever can fly. The band is
therefore in GROUND TRACK above the interface and in ENERGY below it, and
Route::pricedAsEntry says which.

Nothing new was implemented for Mach 9 to 3. That segment already exists and
works - it flew seven of seven onto the strip on 2026-08-31. What it gains
is the route's true length, turns included, in place of a great circle
range.

## What is frozen and what is re-solved every cycle

Corrected by the owner on 2026-08-31, and the correction matters: the
vehicle arrives at TAEM with an error, and from Mach 9 it still has some
eight hundred kilometres to fly, so a plan computed once and never touched
is stale long before the cone. The route splits by CHARACTER, not by time.

FROZEN at TAEM start: the discrete choices - runway end, cone side,
direction of the first turn. Re-choosing these mid-flight is exactly what
the old machinery did, and it is why the vehicle swung between plans and
crossed the approach axis twice on the flight that started this rewrite.

RE-SOLVED every cycle: the join distance, the one continuous parameter.
One dimension, one equation, solved in microseconds, and it moves smoothly,
so the geometry flows rather than jumping. This slider is what absorbs the
accumulated error: arriving with surplus pushes the join further out,
arriving short pulls it in. The speedbrake stays as the fine trim inside
whatever join the slider has settled on.

FROZEN AGAIN once the vehicle enters the final turn. The join circle must
not move under a vehicle that is already on it; from that moment only the
brake trims.

And if the slider reaches its stop with nothing admissible, a full replan of
the discrete choices is allowed - but as a rare, named event with hysteresis
and a log line saying the old plan became unflyable, never as per-cycle
behaviour.

The MFD draws THE COMPUTED ROUTE - the actual arcs, tangent, cone arc and
final of the chosen candidate - not a decorative cone nobody plans to fly.

## Tracking: one law for every leg

Each leg is an arc or a line. The single tracking law: cross-track error
and its rate against the current leg, plus feed-forward bank on arcs
(atan(v^2 / (g R))). Leg advance is by arc-length/geometry, not by state
machine conditions. The vertical channel (glide slope, flare, rollout
braking) is unchanged.

## The handover is gone, and the argument for keeping it was wrong

Done on 2026-09-01. The lateral channel is no longer handed over at all: the
route supplies the bank from Mach 9 to the moment the wheels are on the
ground, and the terminal phase keeps exactly what this document always said
it keeps - the vertical machinery from glide slope capture down, the flare
and the rollout. On the ground the route has nothing to say, because a
rollout is steered with wheels and brakes rather than with bank.

The 0.85 failsafe was still firing until then, and a flight showed it: the
Habana deorbit of 2026-09-01 handed over at 595 m/s, 29 km up and 34 km out,
with zone_in zero - the vehicle never entered the capture zone at all.

My argument for leaving the old legs in place was that they were the only
thing that could land. The owner's answer settles it: they cannot, and that
is why the new one was written. The machinery being kept as a safety net was
the machinery that commanded a turn onto a circle it could not hold, crossed
the approach axis twice and met the ground seventeen kilometres short.

## What is deleted

- The Acquire heading law and the S-turn leg selection.
- The HacTurn entry/exit conditions, including both gates added earlier
  on 2026-08-31 (they defend a state machine that will no longer exist).
- The terminal-phase lateral corridor law and the azimuth deadband use
  below Mach 9.
- The 700 m/s handover as a control transfer.

## What is reused

- The tangent geometry of `core/plan` (CaptureZone) for the eight
  candidates.
- The approach plan's descent integration for the speed profile and the
  dissipation band.
- The vertical machinery of TaemTerminal from glide slope capture down.
- The approach selector's end/side scoring structure, rebuilt on the
  energy band.

## Cost, measured, and the threading question

The owner asked whether the expensive planning could run on its own thread so
it does not stall Orbiter's. Measured first, on 2026-09-01:

    a full route build      0.37 ms
    a join re-solve         0.19 ms

At an acceleration of five hundred that is 0.19 s and 0.10 s of simulated time.
The frame that killed three flights the day before was 128 ms, which is 64 s at
the same acceleration. So the route needs no thread; it is three hundred times
cheaper than the thing that did.

That cost is what it is only because the drag profile's footprint was hoisted
out of the candidate loop. It depends on the speed and the radius alone, and
computing it per candidate meant three range integrals of two hundred steps
each, six hundred and fifty times over.

THE MODULE IS SINGLE THREADED. There is no std::thread, CreateThread, async or
future anywhere in adapter, core, ui or module: everything runs in Orbiter's
simulation thread inside the callbacks, which is why any long frame becomes a
long integration step.

WHERE A THREAD WOULD GENUINELY HELP is the aim search inside buildPlan, the
other 128 ms. It is architecturally suitable - core knows nothing of Orbiter by
design, so the work is a pure function of a copied state snapshot and touches
no simulator API. The honest cost is that the answer arrives STALE: 128 ms at
an acceleration of five hundred is 64 simulated seconds and a hundred
kilometres of flight. That is acceptable for a PLAN, because the tracker
measures the vehicle against it afresh every cycle, and unacceptable for a
COMMAND. So: planning may be threaded, control may not.

WHERE A THREAD IS NOT THE ANSWER is the logging, which was the other half of
that frame. OrbiterAPI.h says in as many words not to write to the log
continuously from inside the simulation loop, and this project already has a
pattern with no measured cost at all - FlightRecorder's own fopen'd file, a
hundred columns ten times a second, which never appears in the frame budget.
The fix is to stop using oapiWriteLog in flight, not to move it to a thread.

## Implementation order

1. `core/plan`: RouteBuilder - candidate construction (eight + degenerate
   joins), speed profile iteration, per-leg radii, dissipation band,
   selection. Pure geometry, unit-tested against drawn cases, no Orbiter.
2. `core/terminal`: RouteTracker - the one tracking law, leg advance,
   handoff to the unchanged vertical machinery at the flare. Unit tests
   with the 3-DOF model.
3. `core/guidance`: the lever swap at Mach 9 - drag to angle of attack
   and brake, bank to the route. The drag reference's range-to-go becomes
   the remaining ROUTE length.
4. Autopilot wiring: compute at Mach 9, publish the route for the MFD and
   the recorder; delete the old legs.
5. `ui`: draw the computed route on the MAP page.
6. Harness: fly the seven, then the owner flies Habana rendered - the
   flight that started this.
