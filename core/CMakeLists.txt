# Platform-independent guidance core.
#
# This target must configure and build on a machine with no Orbiter installed.
# If it ever needs an Orbiter or Windows header, the layering is wrong.

add_library(deorb_core STATIC
  include/deorb/core/Autopilot.h
  include/deorb/core/GuidanceParams.h
  include/deorb/core/Phase.h
  include/deorb/core/Types.h
  include/deorb/core/Vec3.h
  include/deorb/core/VehicleProfile.h
  include/deorb/core/deorbit/DeorbitSolver.h
  include/deorb/core/guidance/DragProfile.h
  include/deorb/core/guidance/DragProfileGuidance.h
  include/deorb/core/guidance/IGuidance.h
  include/deorb/core/nav/Kepler.h
  include/deorb/core/nav/Nav.h
  include/deorb/core/nav/Runway.h
  include/deorb/core/nav/SiteChoice.h
  include/deorb/core/nav/Wind.h
  include/deorb/core/plan/Boundary.h
  include/deorb/core/plan/CaptureWindow.h
  include/deorb/core/plan/CaptureZone.h
  include/deorb/core/plan/CircleTangent.h
  include/deorb/core/plan/Route.h
  include/deorb/core/plan/RouteBuilder.h
  include/deorb/core/plan/Constraints.h
  include/deorb/core/plan/EntryChain.h
  include/deorb/core/plan/FlightPlan.h
  include/deorb/core/plan/Planner.h
  include/deorb/core/plan/TerminalChain.h
  include/deorb/core/terminal/ApproachSelector.h
  include/deorb/core/terminal/HacGeometry.h
  include/deorb/core/terminal/RouteEnergy.h
  include/deorb/core/terminal/RouteTracker.h
  include/deorb/core/terminal/ITerminal.h
  include/deorb/core/terminal/TaemTerminal.h
  src/Autopilot.cpp
  src/GuidanceParams.cpp
  src/Phase.cpp
  src/Types.cpp
  src/plan/CaptureZone.cpp
  src/plan/CircleTangent.cpp
  src/plan/RouteBuilder.cpp
  src/plan/Constraints.cpp
  src/plan/EntryChain.cpp
  src/plan/FlightPlan.cpp
  src/plan/Planner.cpp
  src/plan/TerminalChain.cpp
  src/VehicleProfile.cpp
  src/deorbit/DeorbitSolver.cpp
  src/guidance/DragProfile.cpp
  src/guidance/DragProfileGuidance.cpp
  src/nav/Kepler.cpp
  src/terminal/ApproachSelector.cpp
  src/terminal/RouteEnergy.cpp
  src/terminal/RouteTracker.cpp
  src/terminal/TaemTerminal.cpp
  src/nav/Nav.cpp
  src/nav/Runway.cpp
  src/nav/SiteChoice.cpp
  src/nav/Wind.cpp
)

add_library(deorb::core ALIAS deorb_core)

target_include_directories(deorb_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(deorb_core PUBLIC cxx_std_17)

set_target_properties(deorb_core PROPERTIES FOLDER core)
