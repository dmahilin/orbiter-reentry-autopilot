# Reentry Autopilot for Orbiter 2024

Guidance and control add-on for the Orbiter Space Flight Simulator.

Long-term goal: a configurable descent guidance framework that other people
actually install and use, and that survives future Orbiter versions.

## Scope of version 1

Ship this and nothing more. Every item below the line is a later version.

In scope:

- One vehicle: DeltaGlider.
- One default landing site, selectable but not required to be configured.
- Full automatic flight from orbit to wheel stop, including deorbit burn
  targeting and execution.
- One MFD mode showing the drag-velocity profile, current phase, and errors.
- Zero external add-on dependencies.
- One ready-to-run scenario shipped with the module.

Out of scope for v1, deliberately:

- HUD rendering.
- Capsule and ballistic entry.
- Vacuum and powered descent.
- Any vehicle other than DeltaGlider.

Scope decision, 2026-08-24: deorbit burn targeting was originally deferred and
has been pulled into v1 by the project owner. It is the one item added to the
original v1 list, and the reason is sound: without it the autopilot cannot
produce acceptable entry interface conditions in the first place, so the flight
does not actually start at the entry interface. It starts at the landing site
and works backwards.

What the burn has to target is not discovered by flying. It falls out of the
reference drag profile: the range the entry guidance can fly is the integral of
V / D_ref dV, evaluated at the minimum and maximum profile scale. That pair of
numbers is the entry footprint, and it is available from `core/guidance` before
a single entry has been flown. The burn solves for an entry state inside that
footprint.

The entry guidance can still be developed and scored independently, because the
harness generates scenarios directly at the entry interface and does not need a
burn to do it.

The main project risk is not technical. It is building an excellent guidance
core, exhausting the effort on integration, and never releasing. Do not add to
v1 scope before v1 ships.

## Release principles

These come from observing why existing Orbiter add-ons fail in the wild.

1. **Zero external dependencies.** Do not require ModuleMessagingExt,
   HUDDrawer, or any other third-party library. Link statically. Version
   mismatches in shared dependencies are a leading cause of add-ons crashing
   Orbiter at startup or failing to load with Error 126.
2. **Open source on GitHub with a build that actually works from the README.**
   Add-ons that survive Orbiter version transitions are the ones others can
   recompile without the original author.
3. **Result within five minutes of install.** Load the shipped scenario, press
   one key, watch the vehicle land. No mandatory configuration, no pairing with
   other MFDs before anything happens.
4. **Vehicle profiles are text files, not code.** A user must be able to add a
   new vehicle without recompiling and without contacting the author.
   Otherwise "configurable for many vehicles" is not true.
5. **Read landing sites from Orbiter's own configuration.** Do not maintain a
   hardcoded runway list.

## Environment

Fill these in during the first session and keep them current.

| Item | Value |
| --- | --- |
| Orbiter install path | `C:\Orbiter2024` (Orbiter 2024, build 2024-12-31) |
| SDK architecture (x86 / x64) | **x86** — `14C machine (x86)`, verified 2026-08-24 |
| Visual Studio | Community 2026 (v18.3), MSVC v143 toolset 14.44.35207 added alongside default v145 |
| Build system | CMake (3.19+; VS-bundled 4.1.2 used locally) |
| Project repo path | `C:\Development\Orbiter2024\DeorbMFD` |

Verify architecture before configuring anything:

```
dumpbin /headers "<ORBITER>\Orbitersdk\lib\orbiter.lib" | findstr /i machine
```

`14C machine (x86)` or `8664 machine (x64)`. The CMake generator platform and
the Visual Studio target platform must both match this value. A mismatch shows
up as LNK2019 unresolved external symbol errors, not as an obvious
architecture complaint.

Measured result for this install: `Orbiter.exe`, `Orbiter_ng.exe`, the shipped
plugins and `Orbiter.lib` all report `14C machine (x86)`. Orbiter 2024 is a
32-bit application, so the module builds as Win32 and links against the v143
toolset. Trust `dumpbin`, not any PDF or forum claim about 64-bit builds.

## Hard rules

1. **Never write an Orbiter API call from memory.** Read the actual header in
   `<ORBITER>\Orbitersdk\include\` first — `OrbiterAPI.h`, `VesselAPI.h`,
   `ModuleAPI.h`, `DrawAPI.h`. Signatures differ between Orbiter versions and
   model recall of them is unreliable.
2. **The API Reference Guide in `<ORBITER>\Orbitersdk\doc\` is authoritative.**
   Consult it before inventing behaviour.
3. **Read `<ORBITER>\Orbiter.log` after every test run.** Module load failures,
   API version mismatches, and missing dependencies all report there and
   nowhere else.
4. **Do not invent controller gains.** Any gain in the code is a placeholder
   until it has been flown. Mark placeholders explicitly.
5. **Do not invent DeltaGlider aerodynamic data.** Lift-to-drag ratio and drag
   coefficient versus Mach must be measured in the simulator or read from the
   vessel configuration, never assumed.

## Code style

- Indentation is two spaces. No tabs.
- All comments and identifiers in English. No Cyrillic anywhere in source.
- No emoji in source, comments, log output, or commit messages.
- Plain, direct comments that state why, not what.

## Architecture

Three layers, kept strictly separate so the guidance can be tested without
Orbiter present.

```
core/        Platform-independent guidance. No Orbiter headers, no Windows
             headers. Pure C++ operating on plain structs. Unit-testable and
             runnable against the standalone 3-DOF model. Internally split
             into three parts with stable interfaces between them:

  core/nav/       Navigation and targeting. State propagation, atmosphere-
                  relative velocity, range and azimuth to target, energy.
                  Shared by every guidance strategy.

  core/guidance/  Interchangeable guidance strategy behind one interface.
                  v1 implements drag-profile tracking for lifting entry.
                  Later: bank-only capsule entry, ballistic, powered descent.

  core/terminal/  Interchangeable terminal phase behind one interface.
                  v1 implements TAEM, HAC and runway landing.
                  Later: parachute sequencing, powered soft landing.

  core/deorbit/   Deorbit burn targeting and execution behind one interface.
                  v1 solves for the burn that puts the vehicle on the entry
                  interface conditions the entry guidance asks for. Symmetrical
                  with guidance/ and terminal/: it produces a command and
                  reports when it is done, and knows nothing about Orbiter.

adapter/     Orbiter integration. Reads vessel state through the Orbiter API,
             fills the core input struct, applies core output to control
             effectors. The only layer that includes Orbiter headers.

ui/          MFD mode rendering. Reads core state, draws. Never computes
             guidance.

sim3dof/     Standalone 3-DOF trajectory model used to validate core/ before
             it touches Orbiter. Spherical rotating planet, exponential
             atmosphere, tabulated aerodynamics.

harness/     Batch test rig. Scenario generator, headless run driver, CSV
             telemetry collection, scoring and gain optimisation. See the
             automated test harness section below.
```

The three-way split of `core/` exists because the interfaces cost nothing to
define now, while there is one implementation of each, and are expensive to
retrofit later. Define them generally; implement only the v1 case. Do not
write speculative code for strategies that are out of v1 scope.

The core layer must build and its tests must pass without Orbiter installed.
If a change to `core/` requires an Orbiter header, the design is wrong.

## HUD access (deferred past v1)

Drawing on the HUD from a third-party plugin requires virtual table hooking
(the HUDDrawer SDK approach), which its own author documents as a hack that
may break with API changes, and which was published for Orbiter 2016. A user
compatibility list for Orbiter 2024 reports LaunchMFD's HUD overlay as
non-functional for exactly this reason.

Taking that dependency would violate release principle 1, so HUD is out of v1.

Preferred approach: derive our own vessel class from the DeltaGlider sample in
`<ORBITER>\Orbitersdk\samples\`, which gives legitimate `clbkDrawHUD` and
`clbkRenderHUD` access with no hooking. `clbkRenderHUD` is the one Orbiter
documentation recommends for smoother animation and better external render
engine support.

## Control effector abstraction

Effector mapping is configuration, not code. The autopilot emits axis demands;
a configurable mapping layer decides which effector serves which axis at a
given dynamic pressure and Mach number. This keeps the same guidance usable
across vehicles with different control surfaces.

Handover thresholds are vehicle-specific and must be measured, not copied from
Shuttle values.

## Guidance phase sequence

Reference structure, from the Space Shuttle entry guidance design. The
controller is identical across entry phases 1 to 5; only the reference drag
profile changes.

| Phase | Regulated quantity | Termination |
| --- | --- | --- |
| Deorbit burn | Accumulated delta-v | Target entry flight path angle |
| Preentry | Attitude only, open loop | Drag acceleration threshold |
| Temperature control | Drag, two quadratic segments in velocity | Velocity threshold |
| Equilibrium glide | Constant flight path angle | Drag reaches constant-phase level |
| Constant drag | Constant drag acceleration | Velocity below transition threshold |
| Transition | Drag linear in energy | TAEM interface conditions |
| TAEM | Energy-to-weight ratio, dynamic pressure, ground track | Approach and landing interface |
| Approach and landing | Glide slope, then airspeed, then sink rate | Touchdown |
| Rollout | Centerline and deceleration | Wheel stop |

Bank angle magnitude controls range. Bank angle sign controls crossrange and
is switched by a velocity-dependent azimuth error deadband. These are two
separate loops and must stay separate in code.

## Reference material

- Harpold and Graves, "Shuttle Entry Guidance", 1979 — the source design.
- Glideslope MFD source, `github.com/ADSWNJ/Glideslope` — a working Orbiter
  reentry guidance MFD, Orbiter 2016 vintage. Read for API usage patterns and
  MFD structure, not for the guidance law.
- `MFDTemplate` in `<ORBITER>\Orbitersdk\samples\` — minimal MFD mode skeleton.

## Automated test harness

In-simulator testing is fully scriptable. Do not treat flying as a manual step.

**Headless execution.** `orbiter_ng.exe` runs without a graphics client; all
output goes to the console. Developers use this for long unattended runs and
fixed-timestep testing, reaching several thousand frames per second with
rendering off.

Verified 2026-08-24 on this install, contrary to the December 2025 forum report
that the imgui update left console mode broken:

- `Orbiter_ng.exe -s "Delta-glider\Cape Canaveral"` starts a session and reaches
  the `>` prompt. The scenario argument takes no `.scn` extension; adding one
  produces "Scenario not found" and a critical-error dialog.
- `Orbiter_ng.exe` is only a launcher. It spawns `Modules\Server\Orbiter.exe`
  and exits immediately, so a wrapper script must wait on the child process,
  not on the one it started.
- Headless runs read `Orbiter_NG.cfg`, not `Orbiter.cfg`. Both use the same
  plugin activation block, which Orbiter rewrites on exit:

  ```
  ; === Active plugin list ===
  ACTIVE_MODULES
    DeorbMFD
  END_MODULES
  ```

**Arbitrary initial state, two ways.**

Statically, by generating a scenario file. The relevant lines are `STATUS
Orbiting Earth`, `RPOS x y z`, `RVEL x y z`, `AROT`, `PRPLEVEL`. For surface
starts, `STATUS Landed Earth` with `BASE`, `POS` and `HEADING`. Generating
these from a script is trivial.

Dynamically, from inside the plugin, by filling a `VESSELSTATUS2` struct
(`rbody`, `rpos`, `rvel`, `arot`, `vrot`, `status`, and `surf_lat`,
`surf_lng`, `surf_hdg` for landed state) and applying it. This resets the
vehicle without restarting Orbiter and is the fast path for batch runs.

**Batch launch.** `orbiter.exe -s <path\to\scenario.scn>` starts directly into
a scenario, bypassing the launchpad. A wrapper script can generate a temporary
scenario, launch, wait for process exit, and clean up.

**Logging.** `oapiWriteLog` writes to `Orbiter.log`. For telemetry, write a
separate CSV from the plugin instead — faster and easier to post-process.

## Testing workflow

1. Change `core/`, run its unit tests.
2. Run the trajectory against `sim3dof/`, inspect the drag-velocity plot.
3. Build the Orbiter module, run the headless batch harness over a grid or
   Monte Carlo spread of entry conditions, collect CSV telemetry.
4. Score the runs: landing miss distance, peak heat rate, peak load factor,
   corridor boundary violations, RCS propellant used, bank oscillation
   amplitude. Optimise gains against that score.
5. Read `Orbiter.log` before interpreting any misbehaviour.

Steps 1 to 4 are automatable and should be automated.

What is not automatable is defining the cost function. An optimiser minimises
exactly what it is given: omit a control-activity term and it will return gains
with perfect touchdown accuracy and continuous surface chatter. Weighting the
competing criteria is a human decision because it expresses intent.

Also run the current best case with graphics every few iterations. Numbers do
not show what is immediately visible on screen.
