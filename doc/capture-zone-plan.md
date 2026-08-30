# The capture zone: requirement and implementation plan

Agreed with the project owner on 2026-08-30, in discussion, before any
implementation. This document is written to be sufficient on its own: a session
that has read nothing else must be able to implement from it.

## 1. The problem this solves

Measured on the shipped scenarios, flown headless in Orbiter itself:

- The entry delivered the vehicle to 700 m/s at ranges of 800 to 3000 km from
  the runway, because handover fired on `speed <= 700 OR range <= terminalRange`
  and the OR made the speed branch fire wherever the vehicle happened to be.
- The lateral channel had no schedule; the azimuth deadband swung the
  crossrange from +954 km to -932 km, and 575 km of a 615 km undershoot was
  ground track flown sideways.
- The solved two-reversal schedule that replaced the deadband was blind: it
  switched sign on speed alone, chose an excursion of 1515 km off the great
  circle, and turned the long entries from hundreds of kilometres of miss into
  thousands. Committed as e80ee75, flown, measured, superseded by this plan.
- The plan's own vertical seam: the entry reference reaches 700 m/s at about
  37 km of height; the terminal interface at the same range wants 5.3 km. The
  two chains join by range and disagree by 32 km of height.

The root of all four: nothing states where the entry must END. The capture zone
is that statement.

## 2. Definitions

**Capture zone.** The set of states - position, height, speed, heading - from
which the terminal machinery can take the vehicle to touchdown within the
agreed limits. A property of the runway, the vehicle's performance and the
limits. It does NOT depend on where the vehicle currently is.

**Window.** For a ground position T, a speed v and a heading psi, the interval
of heights [h_lo, h_hi] within which the state (T, h, v, psi) is in the zone.
Computed as below. Empty window = not in the zone at any height.

**Aim point.** The cell of the zone the descent steers toward: the one with the
widest window, evaluated with per-cell headings (section 4). Chosen by the
planner before the burn and held; replanning is v2.

**Corridor (lateral).** The weave band: the bank sign flips when the crosstrack
to the great circle through the aim point (at the aim heading) exceeds +-A.

## 3. The window, exactly

For position T, speed v, heading psi:

1. **Track.** The cheapest of EIGHT paths onto the runway: {2 turn directions}
   x {2 cone sides} x {2 runway ends}. Each path is: the fitting arc on the
   turn circle of THIS speed, the tangent common to the two ORIENTED circles
   (turn circle and alignment cone), the cone arc to the rollout point, the
   final straight. Turn radius R1 = v^2 / (g tan(bank)), bank from
   `approach_bank_limit_deg` = 40 deg. The tangent is between oriented circles:
   on a circle of centre C, radius R, direction d (+1 anticlockwise), the touch
   point of a tangent with unit direction t is T = C + d*R*(t_y, -t_x);
   collinearity gives w . (sin q, -cos q) = -(d2*R2 - d1*R1), two closed-form
   solutions, keep the forward ones. The cone travel direction in world frame
   is d2 = -side (derived from the rollout point flying the landing heading).
   Candidates where the straight segment is non-positive or the tangent does
   not exist are discarded; all eight failing = no path = not in zone.

2. **Energy.** required = glideSlopeAltitude(hac, track) + approachSpeed^2/2g.
   On the steep line that is (track - steepAim)*tan(outerGlideSlope) with
   steepAim = 2000 m and slope 20 deg, threshold head = 180^2/2g = 1651 m.
   corridor = spendFraction * track * tan(outerGlideSlope), with spendFraction
   computed EXACTLY as ApproachSelector::evaluate computes it
   (brakeCd/(cdClean+brakeCd)); its value on this profile is 0.2999. Do not
   hardcode 0.2999 - call the same arithmetic.

3. **Window before limits.** h in [required - corridor - v^2/2g,
   required + corridor - v^2/2g], clamped below at 0 and above at
   H_CAP = 40000 m.

4. **Pressure limits.** Intersect with the altitudes where
   `min_dynamic_pressure` (3600 Pa, measured controllability floor) <=
   0.5*rho(h)*v^2 <= `max_dynamic_pressure` (300000 Pa, the vessel's own
   structural DYNP_MAX). rho(h) from PlanetModel::density - the sampled Orbiter
   atmosphere, never an exponential. At 700 m/s this gives allowed heights
   2..31470 m; the q floor is what caps the window top at speed.

**Stated omissions** (owner's decision, 2026-08-30, may change later): the
S-turn's capacity, the load factor limit in turns, wind. The fitting arc is
charged at the reference slope (slightly optimistic: in the turn the descent is
steeper by 1/cos(bank) on the drag term). The whole fitting arc is priced at
the slice speed. The planar frame around the runway midpoint is good to a few
per cent at 450 km.

## 4. The heading loop, dissolved

The zone depends on heading; the heading at arrival depends on where the aim
point is. No iteration is needed: every candidate cell is evaluated with ITS
OWN heading - the bearing, AT the cell, of the great circle from the vehicle's
current position to that cell (the reciprocal of the bearing from the cell back
to the vehicle). The map is then a function of the vehicle position, which is
correct: it answers "where can we go from here and land".

## 5. Validation numbers

The C++ must reproduce these, computed in the scratchpad implementations the
owner reviewed (planar frame, grid +-450 km):

Zone slices, heading 070, runway 33/15 at the Cape (ends 28.59472,-80.68115 and
28.63473,-80.70734), zone extent along the runway row:

    700 m/s: R1 59.5 km, q-heights 2..31470 m,  zone 21..210 km
    500 m/s: R1 30.4 km, q-heights 0..27109 m,  zone 15..144 km
    300 m/s: R1 10.9 km, q-heights 0..20656 m,  zone  0..84 km
    194 m/s: R1  4.6 km, q-heights 0..15112 m,  zone  0..51 km

Single paths at 700 m/s, heading 070 (positions in km east/north of the runway
midpoint; tolerance ~1% for frame differences):

    from (-120, -60): end 1, side +1, turn left;
      fit 17.9 deg = 18.5 km, tangent 109.6 km, cone 98.0 deg = 10.3 km,
      final 14.1 km, total 152.6 km
    from (-152, -71): fit 13.5 deg = 14.0 km, tangent 147.0 km,
      cone 93.6 deg = 9.9 km, total 185.1 km

Aim point from the real recorded state (the failed deorbit at 100 km:
lat 18.182409, lon 175.185710, 7472.5 m/s, heading 55.8 deg), per-cell
headings, 700 m/s slice:

    aim: -51 km east, +102 km north; heading there 112.5 deg;
    window 5851..31469 m; track to threshold 117.3 km;
    path: fit 59 deg (61.4 km), tangent 39.6 km, cone 21 deg (2.3 km),
    final 14.1 km; great circle from the vehicle 10266 km.

## 6. The flight requirement

1. At the moment ground speed falls to V_H = 700 m/s (`taem_velocity`), the
   state must be a member of the zone: window at its position and heading
   non-empty, height inside it.
2. The aim inside the window is its upper half, but no higher than 0.8 of the
   way to the controllability ceiling. CANDIDATE. Surplus is spendable
   (brake, cone trim); deficit is not.
3. The planner picks the aim point before the burn and refuses the burn if no
   profile arrives in the window (no plan - no burn, step 11 of the rework
   plan).
4. The lateral channel holds a weave of half-width A around the great circle
   through the aim point at the aim heading. The bank sign flips at the
   corridor edges - POSITION feedback, so each reversal corrects the last.
   A = 50 km, CANDIDATE, config key, measured by flights at 30/50/100 km
   (count reversals, extra path, window miss). Expected reversal count at
   50 km: about five per entry (half-period ~ 2*sqrt(2*A*R_lat),
   R_lat = v^2/a_lat, a_lat = D*(L/D)*sin(bank) ~ 4 m/s^2).
5. Handover to TAEM fires on zone MEMBERSHIP with speed <= V_H. The range OR
   is deleted. Failsafe: below 0.85*V_H (CANDIDATE) hand over regardless and
   record the violation - the entry cannot fly slower anyway.
6. The S-turn leg in the terminal machine is not selected (code kept, disabled,
   reason in a comment). Surplus at arrival goes to the brake and the spiral
   trim; more than they absorb is a delivery failure and is recorded as one.

## 7. Implementation steps

Each step compiles, passes tests, and has a gate. Order is strict.

**S1 - crosstrack to an oriented great circle.** `nav::crossTrackToLine(lat,
lon, lineLat, lineLon, lineBearing, radius)`: signed distance from a point to
the great circle through (lineLat, lineLon) with course lineBearing; positive
to the LEFT of the course. Via the circle's normal vector. Unit tests: a point
west of a northbound line is positive; antisymmetry; magnitude against
greatCircleRange for a perpendicular offset.

**S2 - CaptureZone in core/plan/.** `CaptureZone::configure(profile, planet,
hac, runway)`; `windowAt(lat, lon, headingRad, speed) -> {trackLength, hLo,
hHi, valid}`; `bestAim(vehLat, vehLon, speed, halfMetres, cells) -> {lat, lon,
headingRad, window, track, valid}` scanning per-cell headings (section 4).
Density inversion by bisection over PlanetModel::density. No Orbiter headers.
Tests pin section 5's numbers.

**S3 - the plan carries the aim.** FlightPlan gains aimLat, aimLon, aimHeading,
aimWindowLo/Hi, aimTrack, aimValid. buildFlightPlan fills them (zone configured
from the request), and the entry chain's terminalRange becomes aimTrack when
valid. deorb_plan prints the aim block. Gate: the section 5 aim numbers from
the real state.

**S4 - the autopilot watches the zone.** Configure a CaptureZone at engage.
Every update: windowAt(current position, current heading, current speed) ->
published as `zoneWindow()` {lo, hi, member}. Recorder appends three columns:
zone_lo [m], zone_hi [m], zone_in {0,1}. Engage logs the aim point. Gate: a
headless flight has the columns populated and the aim in the log.

**S5 - the corridor law.** `IGuidance::setAimLine(lat, lon, bearing,
halfWidth)`; in DragProfileGuidance::updateBankSign the aim line takes
precedence: crosstrack > +A -> sign toward the line; < -A -> opposite; between
the edges the sign HOLDS (no flipping in the middle). The blind
reversal-schedule branch is deleted; the azimuth deadband stays as the
no-plan fallback. Config: `lateral_corridor = 50000` [m], CANDIDATE, parsed
into the profile. Autopilot hands the aim line from the plan at engage. Gate:
in a flown recording the sign flips only at |crosstrack - A| small, and the
whole-entry crossrange peak is bounded by ~A + one overshoot, against the
1515 km the schedule produced and the 2794 km the deadband produced.

**S6 - handover by membership.** DragProfileGuidance::handover returns
(speed <= taemVelocity AND zoneMember) OR speed <= 0.85*taemVelocity
(failsafe, logged and recorded when it fires). The rangeToGo branch is
deleted. The autopilot feeds membership before asking. Gate: on "Terminal area
to the SLF" and "Entry from forty kilometres to the SLF" the handover happens
with zone_in = 1 and both still land on the runway (they land 1-2 m off
centreline today; that must not regress).

**S7 - S-turn off.** The leg machine never selects Leg::STurn (condition
replaced by false with the reason; code kept for v2). Gate: the two terminal
scenarios unchanged or better.

**S8 - the ROUTE page shows the aim.** The MFD route page draws the great
circle to the aim point and the fitting path from it, and marks the aim with
its window. No gate beyond compiling and looking right; the page is telemetry,
not guidance.

**S9 - flights, and the measured decisions.** Headless, via
harness/flightset.py (it verifies a run happened before scoring it):

  a. "Entry to the SLF": handover must occur with zone_in = 1. Record the
     height-vs-window miss at handover. Expected problem, stated in advance:
     the entry reference delivers 700 m/s at ~37 km against a window top of
     31.5 km. MEASURE the miss first. The candidate levers - releasing the
     40 deg attitude below Mach 8, retuning the profile's terminal scale,
     lowering V_H - are a decision for the owner with the measurement in hand,
     not something to pick silently.
  b. "Deorbit from orbit to the SLF": same gates; crossrange peak under
     ~100 km.
  c. The A sweep: 30/50/100 km on one scenario; count reversals, extra path,
     window miss; fix A as a measured number in the config comment.

## 8. Known risks and open items

- **The vertical miss at handover** (37 km delivered vs 31.5 km ceiling) is
  the likeliest failure of S9a. It is a real defect of the entry profile's
  ending, not of the zone; the zone makes it measurable.
- The aim is frozen at engage. If the entry drifts far enough that the aim's
  own window closes, that is recorded (zone_in goes 0) and lands where step 12
  (replanning, v2) picks it up. Do not silently re-aim.
- Habana produced two different landings from one scenario (-10.9/+3.5 km vs
  -71/+141 km). Unexplained. Verify any new flight through flightset.py's
  checks; do not average repeated runs until this is understood.
- The entry attitude release at Mach 8 (`entry_aoa_end_mach`) carries no
  justification comment; the bank channel saturates wings-level from Mach 14.3.
  Related but separate; measured numbers are in the journal for 2026-08-29.
- spendFraction understates the brake by about a factor of two at the flown
  attitude (measured 2026-08-29: 0.045-0.090 m/m real against 0.048 in the
  band). The zone inherits the selector's conservative number by design - the
  zone must not disagree with the machinery that flies. Fixing the band is its
  own change with its own flights.

## 9. What is deliberately not in this plan

Replanning in flight (v2). Wind (v1 has none). The S-turn as a planned
instrument (v2). Multi-runway choice inside the zone map beyond the four
approaches of the one configured runway. Any change to the drag profile's
gains.
