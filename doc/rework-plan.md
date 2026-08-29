# Rework plan: one plan for the whole flight

Intended for `c:\Development\Orbiter2024\DeorbMFD\doc\rework-plan.md`. Target of the rework is `doc/flight-plan-principles.md`, agreed 2026-08-28. Everything below was measured on this tree today.

## 1. The baseline, pinned 2026-08-28

Measured on tip `1bd60b8`, after the load factor floor was returned to zero. The
figures the plan was drafted against - 25.4 / 143.8 from the brief and 86.0 from
the drafting run - are both superseded.

| command | result |
| --- | --- |
| `python tools/score_one.py build/vs2026/harness/Release/deorb_entrysim.exe config/vehicles/DeltaGlider.cfg` | **36 cases, 0 failures, mean 24.1, worst 84.5** |
| worst case | 8200 km, cross +400 km, fpa -1.0 deg, 13100 kg; miss 159.0 km, cross -174.7 km, 2.07 g, rms 0.78, travel 1151 deg |
| `build/vs2026/tests/Release/deorb_tests.exe` | **103 test cases, 0 failed** |
| worst case run twice with `--quiet 1` | `1,2766.8,159.0,-174.7,7.06,2.07,19769,0.783,1,1151,1,1435.9,-188.7,123.1,-0.00,7.06` byte-identical both times |

Where the 84.5 comes from, so that a movement in it can be read rather than
guessed. Every term is a penalty and the weights are chosen in `sweep.py`:

| term | points | measured |
| --- | --- | --- |
| touchdown off the centreline | 37.7 | 189 m, one point per 5 m |
| crossrange at the terminal interface | 17.5 | 175 km, one point per 10 km |
| range error at the terminal interface | 15.9 | 159 km, one point per 10 km |
| touchdown along the runway | 4.4 | 1436 m against an aim point of 554 m, one point per 200 m |
| heading at touchdown | 3.5 | 7.1 deg, one point per 2 deg |
| total bank travel | 2.9 | 1151 deg, one point per 400 deg |
| touchdown speed | 1.8 | 123 m/s against a design 150 m/s, one point per 15 m/s |
| profile tracking error | 0.8 | dimensionless rms |
| sink rate and load factor | 0.0 | 0.00 m/s and 2.07 g, both inside their limits |

Two thirds of the worst case is lateral: 37.7 points for landing 189 m off the
centreline and 17.5 for arriving 175 km sideways. That is the same defect
section 2C describes, priced.

The grid is deterministic - the same run twice is byte-identical - so every
acceptance gate below for a step that is meant to change nothing is stated as
**exact equality**, not "within noise". A grid run takes about ten minutes, a
single worst case about thirty seconds, a build about two minutes.

## 2. What is actually wrong — three defects, each measured

### A. The deorbit acceptance window is evaluated at the wrong state

```
deorb_probe config/vehicles/DeltaGlider.cfg --state 20 60 400000 7600 0 300 \
            --target 22.99 -82.41 5.0 --budget 300 --mass 15470
  acceptance window: range 7998 to 23606 km, aiming 11803 km
  interface at 4665 s: 7842 m/s, 97.8 km, range to fly 11810 km
deorb_report config/vehicles/DeltaGlider.cfg 7842 97779 15470
  shortest 9168 / nominal 13910 / longest 27820 km
```

`Autopilot.cpp:258` asks `guidance_->footprint(state)` at the **orbital** state and the burn then aims the interface at the nominal it prints there. The solution arrives 242 m/s faster, where the nominal is **13910 km against the 11803 km aimed at — 2107 km of error**. The entry is handed a trajectory it must fly at a profile scale near 1.3 from the first second, with no margin left for anything else. Habana flew the whole entry with `scale` on the 1.800 rail.

### B. The handover is a range obtained by inverting a curve that belongs to the other phase

`TaemTerminal::consumedRangeFrom` (`TaemTerminal.cpp:931-962`) inverts `referenceAltitude`, the landing glide slope, and subtracts a **constant** half-circle spiral at `:959-960`. `TaemTerminal` then regulates `referenceSplitAltitude`. `doc/interface-measurements.md` already tabulates the two: 63 424 m against 29 475 m at 176 km, and 2 983 829 m against 66 931 m at 8200 km. I reproduced the extrapolation directly — in the grid worst case `h_glide` reads **2 882 570 m** at the first sample.

On the Habana recording (`C:/Orbiter2024/deorb_flight_habana.csv`, row 30890, t=4525.46) the handover fired with `predicted` = **82 415 m** of ground track still to fly where `configure()` states it consumes **16.1 km**, at `h_agl` 32 225 m against `href` 19 595 m, `scale` 1.800, `rng_margin` −11 976.

### C. There is no lateral schedule anywhere, and it is what breaks the grid

This is the finding that decides the plan's shape, and it is new. Decomposing the grid worst case at the handover sample (t=1949.90):

| quantity | value |
| --- | --- |
| `range_km` (great circle to target) | 175.14 |
| `cross_km` | −174.69 |
| implied along-track, √(175.14² − 174.69²) | **12.55 km** against the 16.1 km the terminal consumes |
| `az_err_deg` | **94.13** |
| `scale` | 0.500 — the low rail |

`nav::solve` (`Nav.cpp:151-155`) decomposes crossrange **about the current heading**, so −174.69 km means the target is 94 degrees off the nose at 175 km. The famous "159 km miss" is 159.0 = 175.14 − 16.1, and 174.69 of it is the vehicle pointing the wrong way. Along track the entry is 3.6 km short.

How it gets there, traced from the CSV:

| t | range km | cross km | scale | req scale | S-turn deg | energy |
| --- | --- | --- | --- | --- | --- | --- |
| 0.1 | 7921.1 | −0.0 | 1.363 | 1.363 | 0.00 | NOMINAL |
| 100 | 7177.5 | −49.8 | - | 1.641 | 0.00 | NOMINAL |
| 165 | 6695.4 | −139.7 | - | 1.798 | 0.00 | NOMINAL |
| 200 | 6437.2 | −198.8 | - | 1.843 | 12.47 | HIGH |
| 714.7 | 3067.8 | **−1758.8** | 1.800 | — | 34.54 | HIGH |

The range loop sets bank magnitude; the bank **sign** is held until the azimuth error exceeds the deadband, which is 15 deg above 6000 m/s (`DeltaGlider.cfg:547-550`). The vehicle therefore flies up to 15 degrees off the bearing to the target for as long as the range loop wants that bank direction. That drift consumes the entire remaining range authority in the first 165 seconds — required scale 1.363 → 1.798 — **before the S-turn has done anything at all**. The scale then saturates, the guidance declares HIGH, and the S-turn raises the deadband floor further, i.e. deliberately points the vehicle even further away. The target reaches 1758.8 km off the nose. 13 830 of 19 499 entry samples sit on the 1.800 rail; 13 825 of them carry a non-zero S-turn command.

The capability was never the problem. `deorb_report … 7550 93000 13100` gives a footprint of **6847 / 10682 / 21364 km** and 2306 km of usable crossrange; the case needs 8200 km and 400 km. Nothing in the code states a lateral offset the plan permits at a boundary, which is exactly the clause at `flight-plan-principles.md:30`.

A and B are the same defect seen from two sides — a phase aiming at a number derived from something other than the next phase's stated arrival state. C is separate and is not touched by fixing them.

## 3. Where I went against the judges, and why

**Spine.** Two judges chose *strangler*, one chose *backwards*. I take strangler's step skeleton and build its planner **backwards from wheel stop**, which is backwards' whole thesis and is what `CLAUDE.md` already says the design does. Once strangler's Step 3 is cut and its Step 4 is built backwards, the two proposals differ only in where "the planner runs as an observer" sits, and that step is cheap and valuable, so it stays. This is a merge, not a coin toss.

**Strangler's Step 3, the `sim3dof` equation extraction, is cut.** All three judges doubted it and the code is on their side. Every boundary quantity the spec asks for already exists in closed form: `referenceAltitude` gives h(V) (`DragProfile.cpp:403`), `rangeIntegral` gives R(V) as a 200-step trapezoid of dR/dV = V/D (`:458-478`), the footprint loop already propagates heading and lateral offset and discards them at `:521`, `dt = dV/D` is derived and cancelled inside the same integral, and `nav::propagate` already covers coast and burn Keplerially inside `core/`. Step 3 sat first on a strictly sequential spine and its own successor never used it.

**Strangler's Step 6 and backwards' Step 6a are the same edit with two wrong stories attached, and neither survives.** `groundTrackRange` (`ApproachSelector.h:42`) takes a `hacSide` and a `Target`, so it cannot be evaluated without a committed approach. `selectApproach` is called only at `Autopilot.cpp:334` (engage, already past the interface), `:590` (the handover instant) and `:628` (a documented no-op after the lock). `sideChosen_` is set only by `setApproachSide` from inside it. So strangler's Step 6, gated on `sideChosen_`, is a literal no-op on both paths that feed the entry's range target (`Autopilot.cpp:604` and `TaemTerminal.cpp:606`); and backwards' 6a, presented as an isolated ruler change, is in fact the early-approach choice that `a40f0f9` reverted. **The detour arithmetic moves into the handover-state step, where a boundary names an approach, and the entry's ruler and the approach choice move together in one commit measured against the revert's 582.8 / 1028.3 / 243.1.** Nobody gets to pretend they separate.

**Measurement-first is not the spine, but its first commit is.** Mass is in neither recorder — I checked; the Habana header has 79 fields and none of them is mass, lift or wing load. `DragProfile::dragCeiling` returns 1e30 when `mass_ <= 0` and `referenceAltitude` divides by it, so no recorded row can be turned back into a state `core/` will evaluate. That is a hard prerequisite for every plan-versus-flown number in any of the three proposals and it is sixty lines.

**Its `href` reproduction gate is repaired, not adopted whole.** One judge is right that it cannot run as stated: `href = captured_ ? referenceAltitude(range) : referenceSplitAltitude(range)` (`TaemTerminal.cpp:2080`) and `captured_` is a latch that is not recorded. But `referenceSplitAltitude` is pure in range, `captured_` cannot be set while `referenceRange > geometry_.finalDistance` (`:2073`), and `finalDistance = 2·hacRadius + margin` ≈ 12–13 km, so the gate runs unmodified on the rows with `predicted` above that — the large majority of the 2183 rows Habana carries. Recording `captured` is added to step 2 so the remainder becomes checkable too.

**Its headline is not adopted.** I reproduced it exactly (`d_ref_alt − h_split` = 25 128 m at sample zero, median 17 623 m, min 197 m) and it is a difference between a real entry reference and a curve evaluated 7900 km outside any domain it has. `doc/interface-measurements.md` already says so in writing. It is not a diagnostic quantity until there is a planner to say what the boundary should be.

## 4. The regression rule

One rule, applying to every commit. `deorb_tests` is **103 cases, 0 failed** at every commit. For any step marked "no flight change", `score_one.py` must print **exactly 36 cases, 0 failures, mean 24.1, worst 86.0**; the grid is deterministic, so anything else means the step changed behaviour it claimed not to. For a step that is allowed to move the grid, the allowance is **mean ≤ 30.0 and worst ≤ 120.0 for one commit only**, and the following commit must be at or below 24.1 / 86.0. A step that cannot meet that is reverted the same day, the way `a40f0f9` was.

## 5. The steps

### Phase 0 — pin and instrument. No flight change.

**Step 1 — re-pin the baseline.** *Independent.* Run both commands, write the numbers into this file with the date. Nothing else in this plan is interpretable without it. **v1: yes** (it costs nothing and it is the ruler).

**Step 2 — record what a state needs.** *Independent.* Append `mass`, `lift`, `wingload`, `captured` to `adapter/src/FlightRecorder.cpp` (header at `:147-179`, row at `:266-331`) and the first three to `harness/src/EntrySim.cpp` (`:412-441`, `:554-590`). **Appended, never inserted** — the file's own rule at `:174-176`, and `sweep.py` reads the quiet line by position while `tools/score.py` reads the CSV by name.

*Measurement.* `head -1` on a new recording contains `mass`. On the Habana peak-g sample, `wingload` must equal `load_g × mass × g₀ / 190` to three significant figures, cross-checked against `DeltaGlider.cpp:569`. Grid exactly 24.1 / 86.0.

*Breaks.* Nothing. The quiet line is untouched at this step, so `sweep.py:106`'s 16-field check still passes. The 107 existing recordings gain nothing and remain replayable only under an assumed mass, which any later tool must state in its output. **v1: yes, prerequisite for steps 8, 9, 12.**

**Step 3 — constraints as signed margins.** *Independent of step 2.* New `core/include/deorb/core/plan/Constraints.h` + `core/src/plan/Constraints.cpp`: `struct Violation { const char *name; double value, limit, margin; }` and a `check()` returning **signed margins, never a bool**, for the seven at `flight-plan-principles.md:72-83`.

Two of them do not exist today. `maxWingLoad` is required at `VehicleProfile.cpp:223`, parsed at `:464`, asserted in two tests — and used by no computation anywhere in `core/ adapter/ harness/ ui/ sim3dof/`. `min_wing_load` is absent from the profile entirely; add the key, **read −10e3 from `C:/Orbiter2024/Orbitersdk/samples/DeltaGlider/DeltaGlider.h:135`, not from the spec table**, and make it optional defaulting to 0 = not stated so no other profile fails `validate()`. `min_dynamic_pressure = 3600` (`DeltaGlider.cfg:51`) reaches only `TaemTerminal::stallDynPressure` (`:1488`); the entry never sees it, and the grid worst case spends 564.4 s below the airspeed floor.

*Measurement.* On the Habana recording at t=4525.46 the check must name **min dynamic pressure** as binding with the margin `dynp − q_min` = 3593.5 − 3593 = **0.5 Pa** — the "no margin at all" of `flight-plan-principles.md:86`, produced by an instrument rather than found by hand. On the grid worst case, peak wing load must equal `n·m·g/S` = 2.08 × 13100 × 9.81 / 90 ≈ **2970 N/m²** against ±16000, derivable a second way from the printed 2.08 g. Grid exactly 24.1 / 86.0 — if it moves, a limit has been wired into a control path by accident.

*Breaks.* Making `min_wing_load` required would fail every existing profile; caught instantly by `VehicleProfileTests.cpp`. Optional-with-0 avoids it. **v1: yes** — "no plan, no burn" has nothing to refuse with otherwise.

### Phase 1 — the plan as a value, built backwards. No flight change.

**Step 4 — the boundary and the plan, as types.** *Strictly before 5.* `core/include/deorb/core/plan/Boundary.h`: `enum class Milestone` covering the eleven links of `flight-plan-principles.md:17-27` verbatim, and `struct BoundaryState { Milestone; double time, lat, lon, height, speed, heading, alongTrack, crossTrack, energyHeight, dynPressure, loadFactor, bank, aoa; double minArrivalEnergy, maxArrivalEnergy; const char *bandSetBy; bool stated; }`. `core/include/deorb/core/plan/FlightPlan.h`: an ordered vector, the runway plus `hacSide` plus `runwayEnd` identity, `closed`, and a refusal carrying a `Violation`.

The independent variable is **range-to-go along the flown ground track**, and only that. Time compounds and the entry is not time-parameterised. Velocity dies on final. Energy is monotone only until the flare. Range-to-go is monotone throughout, is what the terminal already regulates against, and is what `groundTrackRange` computes from any position.

`HacGeometry.h` is the precedent to copy exactly: a struct in its own header owned by neither party, with free evaluators, created because "two parties have to agree on it and neither can own it" and carrying the 9591.6 m disagreement it was built to end. `FlightPlan` is that move at whole-flight scale.

*Measurement.* Builds with no Orbiter header present (`core/CMakeLists.txt:1-4`). Four new tests: a default plan is invalid and says why; boundaries are monotone in range-to-go. **103 → ~107.** Grid untouched.

*Breaks.* Nothing includes it yet. **v1: yes.**

**Step 5 — the terminal chain, backwards from wheel stop.** *Strictly after 4.* `core/src/plan/TerminalChain.cpp`. Rollout ← touchdown ← flare ← shallow ← steep ← glide-slope capture ← HAC turn ← acquire. Nearly all the arithmetic exists in `TaemTerminal::configure` — `turnBankLimit`, `hacRadius`, `finalDistance` at `:443`, the inner slope at `:445-475`, the flare at `:533-562` — and **`configure(profile, planet, error)` takes no `VehicleState`, no `NavSolution` and no `Target`: it is already a planner.** The work is re-hosting it to return boundaries rather than fill `geometry_`, plus the one genuinely new thing, the arrival-energy band per boundary and the constraint that sets each end. The refusal already generalises: `:572-578` errors when the flare will not close.

This is where the real approach detour is computed, for all four approaches, from `groundTrackRange` — replacing the constant `kPi * (hacRadius + 0.5·pi·hacRadiusGain)` at `:959-960`. It does **not** change flight behaviour yet; `consumedRangeFrom` stays and is the cross-check.

*Measurement.* New `harness/src/PlanReport.cpp` → `deorb_plan`. Two checks against numbers already in hand, and they are the sharpest gate in this plan: (i) straight-in, the plan's terminal-interface range reproduces `configure()`'s printed **16.1 km to within a metre** — same arithmetic re-hosted, any gap is a re-host error; (ii) the four approach detours at the Habana handover reproduce **52 m, 0 m, 50 955 m and 49 243 m** against `consumedRangeFrom`'s constant **21 046 m**. Four predicted numbers, not a direction. Grid exactly 24.1 / 86.0.

*Breaks.* Nothing flown. **v1: yes.**

**Step 6 — the entry chain, backwards to the entry interface, with the lateral offset stated.** *Strictly after 5.* `core/src/plan/EntryChain.cpp`. Run `rangeIntegral` (`DragProfile.cpp:458-478`) as a **sequence** instead of collapsing 200 steps to a scalar — `harness/src/ProfileReport.cpp` already prints exactly that table from outside `core/`. Emit boundaries at the terminal interface (from step 5), corridor entry, S-turn exit and entry, end of high-alpha braking, entry interface. Crossrange and heading at each come from the second loop at `:508-521`, which already integrates dψ = (L/D) sin(bank) dV / V with one reversal at the midpoint velocity and then returns only |cross|. **Keep the reversal velocities. They are the lateral schedule, and they already exist.**

Hypothetical evaluation uses the copy-then-probe pattern already in the tree (`DragProfileGuidance.cpp:560-570`, `ProfileReport.cpp:68-72`); `DragProfile` is copyable PODs. Mach and attitude must be supplied explicitly rather than inherited, because `machAt` and `aoaAt` follow the latched measured condition — `maxEntryMass` (`:213-285`) is already written state-free for that reason and its comment says so. The band comes from `dragCeiling` above (`:178-211`) and `equilibriumDrag` below (`:313-334`); note that `drag()` at `:373` takes a `min` against the ceiling and **no `max` against the floor**, so at scale 0.5 the reference already sits where `:318-321` calls it unflyable. The band makes that visible.

*Measurement.* `deorb_plan`'s footprint at the entry interface reproduces `deorb_report config/vehicles/DeltaGlider.cfg 7550 93000 13100` — **6847 / 10682 / 21364 km, crossrange 3294 bound and 2306 usable — to the metre.** Then the new number: the stated lateral offset at each boundary for the grid worst case, against the flown −1758.8 km peak and −174.7 km arrival. Grid exactly 24.1 / 86.0.

*Breaks.* Nothing flown. **v1: yes.**

**Step 7 — one entry point, taking a state anywhere in the chain.** *Strictly after 6.* A **free function**, not a method: `plan::Plan plan(const PlanRequest &)` where `PlanRequest` carries state, target, runway, preferred end, planet, profile. Nothing in the signature says "on orbit" — that satisfies `flight-plan-principles.md:175-185` and `:200-202` by construction, and it is what lets two plans exist at once later without a second `Autopilot`, which is non-copyable (`Autopilot.h:32-33`). Matching a state into the chain is finding which segment contains its range-to-go.

*Measurement.* `deorb_plan` called with the orbital state, with the entry-interface state, and with a state on the alignment turn must produce **the same boundary table from the shared segments**, to the metre. Grid exactly 24.1 / 86.0. **v1: yes.**

**Step 8 — the planner runs alongside, and the disagreement is recorded.** *Strictly after 7.* `Autopilot::engage` calls `plan()` once after both `configure()` calls and publishes `const plan::Plan &flightPlan() const`. **Nothing reads it to make a decision.** Both recorders gain `plan_id`, `boundary_idx`, `to_go_to_boundary`, `plan_dh`, `plan_dv`, `plan_dcross`, appended. `EntrySim` prints PLANNED against FLOWN at each flown boundary under `--boundaries 1`.

This is the single most valuable step in the plan and it is half a day: it makes the planner falsifiable before it is ever allowed to steer, which is precisely what the approach-during-entry work lacked.

*Measurement.* Two gates. (i) The repaired `href` check: on the Habana rows where `predicted > finalDistance`, the plan's height at the recorded `predicted` must reproduce the recorded `href` to **under 1.0 m**, against a quantisation floor of 0.36 m from `%.0f` at a 20 deg slope. (ii) The disagreements themselves — planned against flown crossTrack at the entry interface, expected to be large. **That gap is the deliverable of this step, not a failure.** Grid exactly 24.1 / 86.0; if `plan()` breaks `engage()` every case returns 1e6 and the mean is a million, so this cannot fail quietly.

*Breaks.* `engage()` now does real work. `plan()` allocates one vector and must not recurse; a plan that does not close sets `closed = false` and changes nothing else. **v1: yes.**

### Phase 2 — hand the reference over. These move the grid.

**Step 9 — the handover becomes a state, and the ruler and the approach choice move with it.** *Strictly after 8. The riskiest step in the plan.*

`IGuidance.h:101`: `setTerminalRange(double)` becomes `setHandoverState(const plan::BoundaryState &)`. `terminalInterfaceAltitude` (`:124`) survives for the display only. `ITerminal.h` gains `plan::BoundaryState handoverState() const`. `Autopilot.cpp:596-605` — the every-cycle refresh that inverts `referenceAltitude` — is deleted; the plan is not rebuilt in flight (`flight-plan-principles.md:51`). `DragProfileGuidance::handover` fires on the boundary state, **keeping the OR** at `:624`/`:638` so it cannot deadlock; the comment at `:630-634` still gives the reason. `TaemTerminal::reset` (`:806-914`) takes the boundary state as the reference it holds, so `leg_` (`:834-864`) and `hacSide_` (`:908`) stop being latched from whichever sample arrived. Fix the ordering fault while in there: `groundTrackRange` is called at `:853` reading `hacSide_` before `:908` assigns it, so a caller that never selects an approach uses the previous engagement's side.

The approach is named by the plan, so the entry's range measurement becomes the ground track around the chosen cone. **The ruler and the choice are one change and are committed together.** Do it as an interface change rather than an added overload, so every stale call site is a compile error.

*Measurement.* Habana first, because it is the along-track case: `deorb_entrysim` reproducing the Habana interface must deliver the handover within **20 km of the 16.1 km** the terminal states, against today's 82.4 km. Then the grid, compared **explicitly against the revert's 582.8 / 1028.3 / 243.1**. If it lands near those, the ruler was never the cause: say so, revert, and stop — do not tune around it. Allowance mean ≤ 30 / worst ≤ 120 for one commit.

*Breaks.* Both strategy interfaces, so `deorb_probe`, `EntrySim`, `FlightRecorder`, `ReentryMFD` and four test files move. All eight `TerminalTests` construct and reset a terminal and will fail to compile — the right failure mode, loud and immediate. **v1: yes. This is the step Habana needs.**

**Step 10 — the lateral schedule.** *Strictly after 9.* The bank sign takes its reversal velocities from the plan's boundary crossTrack, with the azimuth deadband retained as the no-plan fallback (`DragProfileGuidance.cpp:125-152`). Whether an S-turn is flown at all and how large becomes a planned quantity (`:292-311`), per `flight-plan-principles.md:21`.

**Write `tests/LateralTests.cpp` before touching the loop.** No test anywhere flies the entry lateral channel end to end — `TerminalTests.cpp` flies the terminal one only. That is a gate, not a note.

*Measurement.* Grid worst case: `az_err_deg` at the handover must fall from **94.13** toward zero and `cross` from **−174.7 km**; target under 20 km. Required profile scale at t=165 must fall from **1.798** — the drift that consumed the range authority before the S-turn ever fired is the mechanism, and if it does not move, the step did not do what it claims. Expected to move the mean more than any other step: allowance mean ≤ 30 for one commit, next commit at or under 24.1 / 86.0 or revert.

**v1: yes. This is the step the grid needs.**

**Step 11 — no plan, no burn.** *Independent of 9 and 10; after 7.* `DeorbitSolver.cpp:302-323` calls `plan()` on the candidate's **own** entry state and accepts only a plan that closes with no violation. `Sample::rejected` (`DeorbitSolver.h:122`) becomes a `Violation` — a name **and a signed margin**. `Autopilot.cpp:258-272` stops taking the window once at the orbital state. The refusal path already exists and already reaches the MFD (`ReentryMFD.cpp:362-367`) and the log; only its criterion changes.

*Measurement.* The probe command in section 2A. Today it publishes a window aiming **11 803 km** while the accepted solution arrives where the nominal is **13 910 km**. After: the aim point is computed at the arrival state and that 2107 km goes to zero by construction, or the candidate is refused with a named constraint and a signed margin. Then the end-to-end closure the project has never had: feed the probe's printed interface state to `EntrySim` and it must land.

*Breaks.* All eight `DeorbitTests`, caught by the build. **The grid cannot move**: `EntrySim` never calls `setDeorbitBudget` and `System.cpp:426-427` zeroes the budget inside the atmosphere, so the whole harness bypasses the solver — which is also why the gate is decorative until that bypass is understood, and the step must say so in its commit message. **v1: yes** — the shipped scenario starts on orbit and this is the defect that mis-sizes its burn.

### Phase 3 — improvements. Not needed for v1 to fly.

**Step 12 — the concession channel.** *After 8.* `enum class Concession { Overshoot, Comfort, DesignMargin, ReserveDevice }` — `flight-plan-principles.md:110-116` with level 5 absent by construction — plus size, reason and time, appended to both recorders and shown in the MFD's existing red block. *Measurement:* the grid worst case touches down at **1402 m** against `touchdown_aim_point = 554.0` (`DeltaGlider.cfg:480`), so **848 m of concession 1 is being spent silently** and already charged by `sweep.py`'s `cost()`. The announced size must equal 848 m ± 1 m. That is a check the recorder is honest.

**Step 13 — the chain on the MFD.** *After 8.* `drawPlanView` returns "available in the terminal phase" whenever `d.hacRadius <= 0.0` (`ReentryMFD.cpp:663-669`), so it is blank for the entire entry by construction. The boundary table gives it content from engagement. Space is measured and tight: label at `charWidth_`, value at `charWidth_ * 13`, wrap at 26 characters. The page **reads** `flightPlan()` and computes nothing. *Measurement:* the stated entry-interface height equals what `deorb_plan` prints for the same state, or the MFD is a second implementation.

**Step 14 — `deorb_replay` over the corpus.** *After 12.* 107 recordings, 1.10 GB, of which 49 are full deorbits; `tools/score.py` grades the last thirty metres of one. Worth doing — but after something flies differently, and scoped honestly: the pre-step-2 recordings have no mass and are replayable only under an assumed constant, which the tool must print.

**Step 15 — what makes one plan better than another.** *Not v1.* `flight-plan-principles.md:224` lists it as open and `:203-207` insists it is a human decision and explicitly not the harness cost function. Build `double planScore(const Plan &)` and the side-by-side display when replanning is built; leave the weights for the project owner. A score nobody has argued with is worse than no score.

## 6. Ordering, at a glance

| | step | order | grid runs it needs |
| --- | --- | --- | --- |
| 1 | re-pin the baseline | first, before anything | 1, and it IS the baseline |
| 2 | mass, lift, wingload, captured in both recorders | independent | 1 |
| 3 | constraints as signed margins | independent | 1 |
| 4 | `Boundary` and `FlightPlan` types | before 5 | 0, core tests only |
| 5 | terminal chain backwards from wheel stop | after 4 | 1 |
| 6 | entry chain backwards, lateral offset stated | after 5 | 1 |
| 7 | `plan()` takes a state anywhere | after 6 | 1 |
| 8 | planner runs alongside, PLANNED vs FLOWN | after 7 | 1 |
| 9 | the handover becomes a state; ruler and choice move together | after 8 | several - Habana first at 30 s, then the grid |
| 10 | the lateral schedule | after 9 | several |
| 11 | no plan, no burn | after 7, independent of 9 and 10 | 0 - the harness bypasses the solver |
| 12 | concession channel | after 8 | 1 |
| 13 | MFD chain page | after 8 | 0 |
| 14 | `deorb_replay` over the corpus | after 12 | 0 |
| 15 | plan-vs-plan score | not v1 | - |

**Strictly sequential spine: 4 → 5 → 6 → 7 → 8 → 9 → 10.** **Independent: 1, 2, 3 (any order, all before 8), and 11 once 7 exists.** 12, 13, 14 hang off 8 in any order.

**Everything through step 8 leaves the grid at exactly 24.1 / 86.0**, so if the project has to stop there, nothing is broken and the instrument exists. Steps 9 and 10 are the two that change flight behaviour, and each is one commit behind a stated numeric allowance and a same-day revert.

**v1 — needed to fly from orbit to wheel stop: steps 1 through 11.**

No effort estimate is given, and the ones that were here have been removed. They
were invented - the plan carried figures like "two days" and "twelve to thirteen
working days" with nothing behind them, which is the same fault as inventing a
gain. What IS measured, from this repository's own history: 44 commits over four
working sessions totalling about 28 hours, and 13 commits in the 6 hours of
2026-08-28, which included two behaviour changes scored on the grid, one large
experiment built and reverted, and two specifications. The cost that actually
bounds a step is the verification: a grid run is about ten minutes, a single
worst case about thirty seconds, a build about two minutes. The table above
counts grid runs because that is a number, and days are not. **Improvements that can wait: 12, 13, 14. Out of v1: 15.** If time runs short the honest stopping point is **after step 10** — the flown behaviour is fixed and steps 11 to 14 are capability the release does not need to demonstrate a landing, though shipping without 11 means shipping the 2107 km burn-window error, so it should be the last thing dropped.

## 5b. The vertical channel, added 2026-08-29

Found while answering a question about the approach, and it is the defect that
produces the 60-degree dive on every flight.

**Step 16 - the vertical bandwidth comes from a requirement, not from an error
size.** *After 5, independent of 9 and 10.*

The lateral channel derives its bandwidth from a REQUIREMENT: the offset must be
gone by the flare, so the time available is the settling distance over the
approach speed and the frequency is `kSettlingTimeConstants / time`
(`TaemTerminal.cpp:652-657`). No gain appears anywhere; there is a requirement
and there is geometry. It works, and the flown approach tracks the centreline to
a few metres.

The vertical channel has the SAME second-order form - `wn^2 e + 2 zeta wn edot`
at `:1364-1378` - and derives `wn` from `sizingAltitudeError_`, the error that
consumes the load factor allowance. That is a statement about FORCE. It says how
hard to pull and nothing about when to start.

Change it to the lateral pattern, with the requirement the project owner stated:
the height error must be gone by the transition to the shallow slope. Time
available is the range from here to that transition over the speed; the
frequency follows. The loop then tightens as the range closes and acquires lead
by construction.

*And the load factor is the gate on it.* A bandwidth derived from a settling
requirement can ask for more than 3 g. When it does, the requirement is not
achievable from that state and the PLANNER must say so before the flight rather
than the controller discovering it at 15 km - which is the "no plan, no burn"
rule applied to the vertical channel. `wn^2 * error <= allowance_` is the test,
and it is a boundary condition on the plan, not a clamp in the loop.

*Measurement.* On the Habana approach the flight path angle reaches **-61.0 deg
at 15.04 km** and the vehicle overshoots to **2729 m BELOW** the reference at
12.64 km before recovering. Both numbers should fall. The marker is the peak
angle: it should approach the reference 20 degrees. One thirty-second run shows
it long before any grid score.

**Step 17 - the TOO STEEP bound charges the pull-out.** *After 16.*

Throughout that dive the limiter reads TOO STEEP, so the altitude loop is not
governing at all: a bound is, and it permits -2.46 m/s2 of descent held constant
for tens of seconds with no reference to the height that will be needed to
arrest the resulting sink. A saturated second-order law behaves like a relay and
overshoots, which is exactly what the 2729 m is.

The bound has to charge the arrest, in the same form as the S-turn exit fixed on
2026-08-28: permit the descent from which the vehicle can still return to the
reference, `hdot^2 / 2a` against the height remaining, rather than the descent
that looks acceptable at this instant.

*Still unknown:* where -2.46 m/s2 comes from. A value held constant for tens of
seconds is almost certainly saturation against a bound nobody set deliberately,
and it should be identified before either step is written.

## 7. What I am not confident about

**Whether step 9 moves the grid at all, or moves it toward the revert.** The ruler change and the approach choice are one commit by necessity, and the last time the choice moved into the entry the grid went 23.3 → 582.8. My argument that this time is different is that the entry will be measuring the same ground track the approach is flown along, and against a boundary state rather than an inverted glide slope. That is a hypothesis. **The measurement that settles it:** step 9's grid run compared against 582.8 / 1028.3 / 243.1, with the Habana handover error checked first because it is thirty seconds of `EntrySim` and the grid is ten minutes.

**Whether the lateral offset a plan should state is even representable in the frame the code uses.** `nav::solve` decomposes crossrange about the **current heading**, so "the target is 174.69 km off the nose" and "the vehicle is 174.69 km off a planned track" are different statements and the code can only make the first. Step 6 states the second. **The measurement that settles it:** after step 8, log both for the grid worst case and check whether the planned lateral offset and the flown `cross_km` are the same quantity where the heading error is small. If they are not, `Boundary::crossTrack` needs a runway-referenced frame and step 6 grows by half a day.

**Whether 3600 Pa and 4030 Pa can both be honoured.** `flight-plan-principles.md:92-97` says the floor in a steep bank reaches 4272 Pa, above the ceiling, and requires the planner to check rather than assume. I have not checked whether the corridor is ever empty on a real case. **The measurement that settles it:** step 3's constraint check run at every sample of the Habana recording and of the grid worst case, reporting whether the floor ever exceeds the ceiling and for how long.

**Whether `min_profile_scale = 0.5` and `max_profile_scale = 1.8` are the right rails.** They are undecorated literals at `DeltaGlider.cfg:552-553` with no derivation and no CANDIDATE marking, emitted as constants by `tools/gen_deltaglider_profile.py`, and the grid worst case traverses the whole band and sits on both rails. That is a hard-rule violation (never invent gains). I have deliberately not touched them, because step 6's band is what will say what they should be. **The measurement that settles it:** step 6 reporting, for each grid case, the scale the plan requires at every boundary and how much of the band is unreachable because `drag()` has no floor against `equilibriumDrag`.

**Whether the harness can grade step 11 at all.** `System.cpp:426-427` zeroes the deorbit budget inside the atmosphere and `EntrySim` never sets one, so the entire harness bypasses the solver. Step 11's gate is therefore graded by `deorb_probe` and by one full Orbiter flight, not by the grid. **The measurement that settles it:** run the shipped scenario with graphics after step 11 and read `C:/Orbiter2024/Orbiter.log` — which the project rules require before interpreting any misbehaviour, and which no amount of harness work replaces.

**Files that carry the load:** `c:\Development\Orbiter2024\DeorbMFD\core\src\terminal\TaemTerminal.cpp` (`configure` from `:265`, `consumedRangeFrom` `:931-962`, the constant spiral `:959-960`, the reset latches `:834-864` and `:908`, the `href` switch `:2080`), `c:\Development\Orbiter2024\DeorbMFD\core\src\Autopilot.cpp` (`:258-272`, `:334`, `:590`, `:604`, `:628`), `c:\Development\Orbiter2024\DeorbMFD\core\src\guidance\DragProfile.cpp` (`:403-419`, `:458-478`, `:484-521`), `c:\Development\Orbiter2024\DeorbMFD\core\src\guidance\DragProfileGuidance.cpp` (`:125-152`, `:292-311`, `:560-570`), `c:\Development\Orbiter2024\DeorbMFD\core\src\deorbit\DeorbitSolver.cpp` (`:295-323`), `c:\Development\Orbiter2024\DeorbMFD\core\include\deorb\core\terminal\HacGeometry.h`, `c:\Development\Orbiter2024\DeorbMFD\adapter\src\FlightRecorder.cpp`, `c:\Development\Orbiter2024\DeorbMFD\harness\src\EntrySim.cpp`, `c:\Development\Orbiter2024\DeorbMFD\harness\sweep.py`, `C:\Orbiter2024\deorb_flight_habana.csv`.