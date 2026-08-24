# Reentry Autopilot for Orbiter 2024

Automatic entry guidance from entry interface to wheel stop, plus an MFD mode
showing the drag-velocity profile, the current guidance phase and the tracking
errors.

No third-party add-on dependencies. The only thing you need is Orbiter itself.

**Status: early development.** The module loads, registers the `Reentry AP` MFD
mode, and displays live navigation state. The guidance and terminal strategies
are not implemented yet, so it does not fly anything. Do not expect a landing.

## Build

Requirements:

- Orbiter 2024
- Visual Studio 2022 with "Desktop development with C++", or Visual Studio 2026
  with the MSVC v143 toolset component added
- CMake 3.21 or later

Orbiter 2024 is a **32-bit** application. The module must be built for Win32;
a 64-bit build fails at link time with unresolved externals.

```
cmake --preset vs2022
cmake --build --preset vs2022-release
```

On Visual Studio 2026 use the `vs2026` preset instead, which selects the same
v143 toolset.

The build finds Orbiter automatically at `C:\Orbiter2024` or `C:\Orbiter`. For
any other location, set `ORBITER_ROOT`:

```
cmake --preset vs2022 -DORBITER_ROOT="D:/Games/Orbiter"
```

The plugin is written straight to `<ORBITER>\Modules\Plugin\DeorbMFD.dll`, so
there is no copy step.

## Run

1. Start Orbiter, open the **Modules** tab in the Launchpad and tick
   **Reentry autopilot**.
2. Load a scenario and select the **Reentry AP** mode on any MFD.

## Tests

The guidance core has no dependency on Orbiter and its tests run without it
installed:

```
cmake --preset core-only
cmake --build --preset core-only-debug
ctest --preset core-only-debug
```

If `core/` ever needs an Orbiter header, that is a layering bug, not a build
problem.

## Layout

| Directory | Contents |
| --- | --- |
| `core/` | Platform-independent guidance. No Orbiter or Windows headers. |
| `core/nav/` | Navigation and targeting: range, azimuth, energy. |
| `core/guidance/` | Entry guidance strategy interface. |
| `core/terminal/` | Terminal phase strategy interface. |
| `adapter/` | Orbiter integration. The only layer that includes Orbiter headers. |
| `ui/` | MFD mode rendering. Never computes guidance. |
| `module/` | Plugin entry point and resources. |
| `sim3dof/` | Standalone 3-DOF model used to validate `core/` without Orbiter. |
| `harness/` | Batch test rig. |
| `tests/` | Core unit tests. |

## Licence

MIT.
