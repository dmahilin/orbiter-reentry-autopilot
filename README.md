# Reentry Autopilot for Orbiter 2024

Automatic descent from orbit to wheel stop for the [Orbiter Space Flight
Simulator](https://orbit.medphys.ucl.ac.uk/): deorbit burn targeting, lifting
entry guidance, terminal area energy management, approach and landing. It
installs as one MFD mode called **Reentry AP**.

No third-party add-on dependencies. Orbiter itself is the only requirement.

## Status

**DeltaGlider: flies.** Engage it in orbit and it solves the deorbit burn, flies
it, holds the entry attitude through the hypersonic phase, plans the terminal
route, tracks the glide slope and rolls to a stop on the runway. The flight of
2026-09-02 to the Shuttle Landing Facility touched down 12 m left of the
centreline and stopped on the strip.

**Space Shuttle (Atlantis): loads, but is not tuned.** A profile is shipped and
the MFD will come up, so the terminal phase can be flown and looked at. Do not
expect a landing. The aerodynamic table in it is genuinely derived from the
Shuttle's own lift function in the Orbiter SDK sample, but everything else —
reaction control torques, pitch authority, speedbrake area, approach speed, the
load ceiling and every tuned gain — is still the DeltaGlider's, and those belong
to a 12 tonne glider with 90 m² of wing while Atlantis is 77.6 tonnes empty.
Those numbers have to be measured before the Shuttle can be flown for real. See
[Adding or tuning a vehicle](#adding-or-tuning-a-vehicle).

Any other vehicle needs a profile of its own; without one the MFD reports that
it has no profile for the class and does nothing.

## Requirements

- **Orbiter 2024** (build 2024-12-31 or later).
- **Visual Studio 2022** with the *Desktop development with C++* workload, or
  **Visual Studio 2026** with the MSVC **v143** toolset component added.
- **CMake 3.19** or later. The one bundled with Visual Studio works.

Orbiter 2024 is a **32-bit** application, so the module is built for Win32. A
64-bit build fails at link time with unresolved externals; that is the symptom
of an architecture mismatch, not of a missing library.

## Install

Building *is* installing. There is no copy step and no archive to unpack.

```
git clone https://github.com/dmahilin/orbiter-reentry-autopilot.git
cd orbiter-reentry-autopilot
cmake --preset vs2022
cmake --build --preset vs2022-release
```

On Visual Studio 2026 use the `vs2026` preset instead; it selects the same v143
toolset.

The build finds Orbiter automatically at `C:\Orbiter2024` or `C:\Orbiter`. For
any other location, name it once at configure time:

```
cmake --preset vs2022 -DORBITER_ROOT="D:/Games/Orbiter"
```

Three things are written into the Orbiter installation:

| What | Where |
| --- | --- |
| The plugin | `<Orbiter>\Modules\Plugin\DeorbMFD.dll` |
| Vehicle profiles | `<Orbiter>\Config\DeorbMFD\*.cfg` |
| Example scenarios | `<Orbiter>\Scenarios\DeorbMFD\*.scn` |

Your own `Config\DeorbMFD\site.json` is never overwritten by a build. Only
`site.example.json` is reinstalled.

## First flight

1. Start Orbiter. On the Launchpad open the **Modules** tab and tick **Reentry
   autopilot**.
2. On the **Scenarios** tab open the **DeorbMFD** folder and pick
   *Deorbit from a 400 km orbit to the Shuttle Landing Facility*.
3. In the simulator select the **Reentry AP** mode on either MFD — press the
   mode button, then pick it from the list.
4. Press **E**, or the **ENG** button beside the MFD.

That is the whole procedure. The autopilot flies the rest, including time
acceleration, which it raises and lowers by itself according to what the flight
needs. Do not drive the acceleration by hand while it is engaged.

Read `<Orbiter>\Orbiter.log` if the module does not appear in the Modules tab.
Load failures report there and nowhere else.

## Controls

On the main page:

| Key | Button | Does |
| --- | --- | --- |
| `E` | ENG | Engage or disengage the autopilot |
| `S` | SIT | Open the landing site page |
| `P` | MAP | Show or hide the map |

With the map shown, `=` and `-` zoom it.

On the landing site page: `S` next site, `R` next runway end, `A` hand the
choice back to the autopilot, `V` save the choice to `site.json`, `B` back.

## Choosing where to land

In order of precedence:

1. **The scenario.** A `TARGET <site name>` line in the MFD's own block of a
   scenario file wins over everything else. The shipped scenarios use this.
2. **`<Orbiter>\Config\DeorbMFD\site.json`.** Copy `site.example.json` beside it
   and edit it. The file is commented and takes a site name as a substring of
   the base name Orbiter uses.
3. **The autopilot.** With neither of the above it chooses a reachable runway
   itself.

Runway coordinates, headings, lengths and elevations always come from Orbiter's
own base configuration, so scenery add-ons work without anything being
registered here.

## Adding or tuning a vehicle

A vehicle profile is a plain text file named after the vessel class, for example
`Config\DeorbMFD\DeltaGlider.cfg`. No recompilation and no code change is needed
to add one. The file carries, among other things:

- the aerodynamic table — lift and drag coefficient against Mach number and
  angle of attack;
- the pitch authority curve — the dynamic pressure at which each attitude stops
  being holdable;
- reaction control torques, reference area, speedbrake area, mass limits;
- the glide slopes, aim points and flare geometry;
- the guidance gains.

Two rules, learned the hard way and worth repeating: **do not invent
aerodynamic data** and **do not invent gains**. Everything above either comes
out of the vessel's own source or configuration, or is measured in the
simulator. `tools/gen_atlantis_profile.py` shows the first approach — it
evaluates the Shuttle's lift function from the SDK sample rather than copying
numbers from another vehicle. `tools/aoa_limit.py` shows the second.

## Running the guidance without Orbiter

The guidance core has no dependency on Orbiter and its tests build and run on a
machine that has never had it installed:

```
cmake --preset core-only
cmake --build --preset core-only-debug
ctest --preset core-only-debug
```

If anything in `core/` ever needs an Orbiter header, that is a layering bug.

## Layout

| Directory | Contents |
| --- | --- |
| `core/` | Platform-independent guidance. No Orbiter or Windows headers. |
| `core/nav/` | Navigation and targeting: range, azimuth, energy. |
| `core/guidance/` | Entry guidance: the reference drag profile and its loops. |
| `core/terminal/` | Terminal area, approach, flare and rollout. |
| `core/plan/` | Deorbit targeting, the capture zone and the terminal route. |
| `adapter/` | Orbiter integration. The only layer that includes Orbiter headers. |
| `ui/` | MFD rendering. Never computes guidance. |
| `module/` | Plugin entry point, resources and the install steps. |
| `sim3dof/` | Standalone 3-DOF model used to validate `core/` without Orbiter. |
| `harness/` | Batch test rig and reporting tools. |
| `tools/` | Profile generators and flight analysis. |
| `doc/journal.md` | The project chronicle: what was measured, decided and refuted. |

## Licence

MIT. See [LICENSE](LICENSE).
